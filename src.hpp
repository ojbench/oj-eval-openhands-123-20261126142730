#include "fstream.h"
#include <vector>
#include <cstring>

// 磁盘事件类型：正常、故障、更换
enum class EventType {
  NORMAL,  // 正常：所有磁盘工作正常
  FAILED,  // 故障：指定磁盘发生故障（文件被删除）
  REPLACED // 更换：指定磁盘被更换（文件被清空）
};

class RAID5Controller {
private:
  std::vector<sjtu::fstream*> drives_;
  int blocks_per_drive_;
  int block_size_;
  int num_disks_;

  // In-memory cache: [disk][block_offset] -> char[block_size_]
  std::vector<std::vector<std::vector<char>>> cache_;
  bool disk_failed_[256];

  // Map logical block_id to physical (disk, offset)
  void map_block(int block_id, int& disk, int& offset) const {
    int data_disks = num_disks_ - 1;
    int stripe = block_id / data_disks;
    int pos = block_id % data_disks;
    int parity_disk = stripe % num_disks_;

    if (pos < parity_disk) {
      disk = pos;
    } else {
      disk = pos + 1;
    }
    offset = stripe;
  }

  // Read a physical block from disk into buffer
  void read_physical(int disk, int offset, char* buf) const {
    drives_[disk]->seekg(offset * block_size_, std::ios::beg);
    drives_[disk]->read(buf, block_size_);
  }

  // Write a physical block from buffer to disk
  void write_physical(int disk, int offset, const char* buf) const {
    drives_[disk]->seekp(offset * block_size_, std::ios::beg);
    drives_[disk]->write(buf, block_size_);
    drives_[disk]->flush();
  }

  // Reconstruct a failed/replaced disk's data from remaining disks
  void reconstruct_disk(int target_disk) {
    for (int s = 0; s < blocks_per_drive_; s++) {
      std::vector<char> xor_buf(block_size_, 0);

      for (int d = 0; d < num_disks_; d++) {
        if (d == target_disk) continue;

        int pdisk = s % num_disks_;
        std::vector<char> buf(block_size_, 0);
        
        if (d == pdisk) {
          // This disk holds parity for this stripe
          read_physical(d, s, buf.data());
        } else {
          // Determine position of this data disk within the stripe
          int dp = (d < pdisk) ? d : (d - 1);
          if (dp < num_disks_ - 1) {
            read_physical(d, s, buf.data());
          }
        }
        
        // XOR into result
        for (int i = 0; i < block_size_; i++) {
          xor_buf[i] ^= buf[i];
        }
      }

      // xor_buf now contains the reconstructed data for target_disk at stripe s
      for (int i = 0; i < block_size_; i++) {
        cache_[target_disk][s][i] = xor_buf[i];
      }
      
      // Write reconstructed data back to the target disk file
      write_physical(target_disk, s, xor_buf.data());
    }
  }

  // Recompute parity for a given stripe and update cache
  void compute_parity(int stripe) {
    int pdisk = stripe % num_disks_;
    std::vector<char> new_parity(block_size_, 0);

    for (int d = 0; d < num_disks_; d++) {
      if (d == pdisk) continue;
      int dp = (d < pdisk) ? d : (d - 1);
      if (dp < num_disks_ - 1) {
        for (int i = 0; i < block_size_; i++) {
          new_parity[i] ^= cache_[d][stripe][i];
        }
      }
    }

    // Update parity in cache
    for (int i = 0; i < block_size_; i++) {
      cache_[pdisk][stripe][i] = new_parity[i];
    }
  }

public:
  RAID5Controller(std::vector<sjtu::fstream*> drives, int blocks_per_drive,
                  int block_size = 4096) {
    drives_ = drives;
    blocks_per_drive_ = blocks_per_drive;
    block_size_ = block_size;
    num_disks_ = drives.size();

    cache_.resize(num_disks_);
    for (int i = 0; i < num_disks_; i++) {
      cache_[i].resize(blocks_per_drive_, std::vector<char>(block_size_, 0));
    }

    std::memset(disk_failed_, 0, sizeof(disk_failed_));
  }

  void Start(EventType event_type_, int drive_id) {
    if (event_type_ == EventType::NORMAL) {
      // Load all disk data into cache
      for (int d = 0; d < num_disks_; d++) {
        for (int b = 0; b < blocks_per_drive_; b++) {
          read_physical(d, b, cache_[d][b].data());
        }
      }
      // Reset failed disk tracking
      std::memset(disk_failed_, 0, sizeof(disk_failed_));
    } else if (event_type_ == EventType::FAILED) {
      // Mark disk as failed and reconstruct its data
      disk_failed_[drive_id] = true;
      reconstruct_disk(drive_id);
    } else if (event_type_ == EventType::REPLACED) {
      // Reset failed status for replaced disk
      disk_failed_[drive_id] = false;
      // Clear cache for replaced disk and reconstruct from remaining disks
      for (int b = 0; b < blocks_per_drive_; b++) {
        std::memset(cache_[drive_id][b].data(), 0, block_size_);
      }
      reconstruct_disk(drive_id);
    }
  }

  void Shutdown() {
    for (int d = 0; d < num_disks_; d++) {
      if (drives_[d]) {
        drives_[d]->close();
      }
    }
  }

  void ReadBlock(int block_id, char* result) {
    int disk, offset;
    map_block(block_id, disk, offset);

    if (disk_failed_[disk]) {
      // Read from reconstructed cache
      std::memcpy(result, cache_[disk][offset].data(), block_size_);
    } else {
      // Read from cache
      std::memcpy(result, cache_[disk][offset].data(), block_size_);
    }
  }

  void WriteBlock(int block_id, const char* data) {
    int disk, offset;
    map_block(block_id, disk, offset);
    int stripe = offset;

    // Save old data from cache
    std::vector<char> old_data(block_size_);
    std::memcpy(old_data.data(), cache_[disk][offset].data(), block_size_);

    // Update data in cache
    std::memcpy(cache_[disk][offset].data(), data, block_size_);

    // Write data to disk if not failed
    if (!disk_failed_[disk]) {
      write_physical(disk, offset, cache_[disk][offset].data());
    }

    // Recompute parity for this stripe
    compute_parity(stripe);

    int pdisk = stripe % num_disks_;
    // Write parity to disk if not failed
    if (!disk_failed_[pdisk]) {
      write_physical(pdisk, stripe, cache_[pdisk][stripe].data());
    }
  }

  int Capacity() {
    return (num_disks_ - 1) * blocks_per_drive_;
  }
};
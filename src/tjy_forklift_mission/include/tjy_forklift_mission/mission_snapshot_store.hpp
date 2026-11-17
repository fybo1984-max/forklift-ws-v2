#ifndef TJY_FORKLIFT_MISSION__MISSION_SNAPSHOT_STORE_HPP_
#define TJY_FORKLIFT_MISSION__MISSION_SNAPSHOT_STORE_HPP_

#include <filesystem>
#include <optional>
#include <string>

#include "tjy_forklift_mission/mission_cycle.hpp"

namespace tjy_forklift_mission
{

enum class SnapshotSaveStatus
{
  kCommitted,
  kFailedBeforeCommit,
  // rename() succeeded but the parent-directory fsync failed. The new file is
  // visible now, but survival across sudden power loss is not proven.
  kCommittedDurabilityUncertain,
};

enum class SnapshotLoadStatus
{
  kLoaded,
  kNotFound,
  kInvalid,
  kIoError,
};

struct SnapshotSaveResult
{
  SnapshotSaveStatus status{SnapshotSaveStatus::kFailedBeforeCommit};
  std::string detail;
};

struct SnapshotLoadResult
{
  SnapshotLoadStatus status{SnapshotLoadStatus::kInvalid};
  std::optional<MissionSnapshot> snapshot;
  std::string detail;
};

// 写者必须在读取基线之前取得本会话，并持有至任务退出/维护提交完成。
// 对父目录inode作非阻塞flock，无需另建易被替换的锁文件；只读预览无需此锁。
class MissionSnapshotWriteLock final
{
public:
  explicit MissionSnapshotWriteLock(const std::filesystem::path & snapshot_path);
  ~MissionSnapshotWriteLock();
  MissionSnapshotWriteLock(const MissionSnapshotWriteLock &) = delete;
  MissionSnapshotWriteLock & operator=(const MissionSnapshotWriteLock &) = delete;
private:
  int descriptor_{-1};
};

class MissionSnapshotStore final
{
public:
  explicit MissionSnapshotStore(std::filesystem::path path);

  SnapshotSaveResult save(const MissionSnapshot & snapshot) const noexcept;
  // 首次任务初始化只能创建缺失文件；即使另一进程同时创建，也绝不覆盖
  // 已存在的物理任务状态。
  SnapshotSaveResult save_if_absent(const MissionSnapshot & snapshot) const noexcept;
  // 调用者持有MissionSnapshotWriteLock；核对完整基线，先持久备份，再原子提交。
  // 备份已存在则拒绝，避免失败后的盲目重复写入。
  SnapshotSaveResult save_manual_reset(
    const MissionSnapshot & expected, const MissionSnapshot & replacement) const noexcept;
  std::filesystem::path manual_reset_backup_path(const MissionSnapshot & expected) const;
  SnapshotLoadResult load() const noexcept;

  const std::filesystem::path & path() const noexcept;

private:
  std::filesystem::path path_;
};

}  // namespace tjy_forklift_mission

#endif  // TJY_FORKLIFT_MISSION__MISSION_SNAPSHOT_STORE_HPP_

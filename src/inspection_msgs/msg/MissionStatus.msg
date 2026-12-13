# 巡检任务的完整状态快照，10 Hz 发布。
std_msgs/Header header

# IDLE / INSPECT / REVISIT / RETURN / FAULT / DONE
string state

# 当前巡检航点序号（0 基），DONE 时等于航点总数
uint32 waypoint_index

# 巡检航点总数
uint32 waypoint_total

# 等待复查的缺陷数量
uint32 pending_defects

# 已完成复查的缺陷数量
uint32 revisited_defects

# 累计上报的缺陷总数（含已去重丢弃）
uint32 total_defects

# 进入 FAULT 的原因，其他状态为空串
string fault_reason

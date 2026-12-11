# 比赛阶段与当前阶段剩余时间。
uint8 NOT_START = 0
uint8 PREPARATION = 1
uint8 SELF_CHECKING = 2
uint8 COUNT_DOWN = 3
uint8 RUNNING = 4
uint8 GAME_OVER = 5

uint32 timestamp_ms
uint8 game_progress
uint16 stage_remain_time_s  # 秒

# 裁判血量；bit 12-15 保留。有效位为 0 表示缺失，不能按零血量使用。
uint32 timestamp_ms
uint16 hp_valid_mask
uint16 red_1_hp       # bit 0
uint16 red_3_hp       # bit 1
uint16 red_4_hp       # bit 2
uint16 red_7_hp       # bit 3
uint16 blue_1_hp      # bit 4
uint16 blue_3_hp      # bit 5
uint16 blue_4_hp      # bit 6
uint16 blue_7_hp      # bit 7
uint16 red_base_hp    # bit 8
uint16 blue_base_hp   # bit 9
uint16 outpost_r_hp   # bit 10
uint16 outpost_b_hp   # bit 11

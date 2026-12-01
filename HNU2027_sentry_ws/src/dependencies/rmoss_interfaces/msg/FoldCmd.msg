# Desired mechanism posture. Angles are configured in the robot base.
uint8 UNFOLD = 0
uint8 FOLD = 1

# Task id follows the original RMOSS command convention.
# A retry of the same posture after a fault uses a new tid.
uint8 tid
uint8 command 0

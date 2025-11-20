#!/bin/bash
# ==========================================
# IsaacLab RL-Training Launcher with WandB
# ==========================================

PROJECT_NAME="H12Reach"
ENTITY_NAME="lee081847-kyung-hee-university"     # wandb 팀/엔티티 이름 (예: openai, unitree 등)
RUN_NAME="h12_reach"      # WandB에 표시될 실험 이름
TASK_NAME="H12_Reach"    # gym.register()에 등록한 태스크 이름
NUM_ENVS=4096                     # 병렬 환경 개수
DEVICE="cuda:0"                   # 학습할 GPU 디바이스
SEED=42                          # 랜덤 시드
MAX_ITER=10000                    # 학습 iteration 수

# ---- 실행 명령 ----
python3 train.py \
  --task=${TASK_NAME} \
  --num_envs=${NUM_ENVS} \
  --track=true \
  --wandb-project-name=${PROJECT_NAME} \
  --wandb-entity=${ENTITY_NAME} \
  --wandb-name=${RUN_NAME} \
  --headless

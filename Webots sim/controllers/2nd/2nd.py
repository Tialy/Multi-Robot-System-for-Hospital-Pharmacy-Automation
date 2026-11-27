#!/home/ganesh/webots_projects/1st_rl/controllers/generic/rl_env/bin/python

"""
first.py — Training loop for SkidBot Enhancement Layer (Staged Curriculum)

Usage
-----
  Normal start / resume:
      python first.py

  Resume with a specific curriculum stage (e.g. you know it was in stage 2):
      Set RESUME_STAGE = 2 below before running.

Logs
----
  Stage       : current curriculum stage (1/2/3)
  AvgReward   : mean episode reward over last LOG_INTERVAL episodes
  Success     : % episodes where goal was fully reached
  WP Hit      : % episodes where at least next_wp was reached
  ε           : current exploration rate
  Steps       : steps in last episode
"""

import signal
import sys

from env import WebotsNavEnv
from dqn_agent import DQNAgent

# ── Config ────────────────────────────────────────────────────────────────────
CHECKPOINT_PATH  = "skidbot_enhancement.pth"
BEST_MODEL_PATH  = "skidbot_best.pth"
SAVE_INTERVAL    = 50
LOG_INTERVAL     = 10
TRAIN_PER_STEP   = 2

# Set this if resuming mid-curriculum (1, 2, or 3). 0 = auto-detect from ep count.
RESUME_STAGE     = 1

# Epsilon to resume at — set lower than 1.0 to preserve learned behaviour
RESUME_EPSILON   = 0.4   # ignored if starting fresh (epsilon stays at 1.0)

# Early stopping — stop if no improvement for this many episodes
PATIENCE         = 600

# ── Init ──────────────────────────────────────────────────────────────────────
env     = WebotsNavEnv()
agent   = DQNAgent(state_dim=11, action_dim=7)
episode = agent.load(CHECKPOINT_PATH)

# If resuming an existing checkpoint, soften epsilon
if episode > 0:
    agent.epsilon = RESUME_EPSILON
    print(f"[INFO] Resumed — epsilon reset to {RESUME_EPSILON}")

# Set curriculum stage
if RESUME_STAGE > 0:
    env.set_stage(RESUME_STAGE)

# ── Graceful shutdown ─────────────────────────────────────────────────────────
def save_on_exit(sig, frame):
    print("\n[INFO] Interrupt — saving …")
    agent.save(CHECKPOINT_PATH, episode)
    sys.exit(0)

signal.signal(signal.SIGINT,  save_on_exit)
signal.signal(signal.SIGTERM, save_on_exit)

# ── Running stats ─────────────────────────────────────────────────────────────
recent_rewards  = []
recent_success  = []
recent_wp_hit   = []

best_avg        = -float('inf')
no_improve      = 0

# ── Main loop ─────────────────────────────────────────────────────────────────
while env.robot.step(env.timestep) != -1:

    state          = env.reset()
    done           = False
    episode_reward = 0.0
    steps          = 0
    reached_goal   = False
    reached_wp     = False

    # ── Episode ───────────────────────────────────────────────────────────
    while not done:
        if env.robot.step(env.timestep) == -1:
            break

        action                   = agent.select_action(state)
        next_state, reward, done = env.step(action)

        if reward > 40.0:
            reached_wp   = True
        if reward > 90.0:
            reached_goal = True

        agent.store(state, action, reward, next_state, done)

        for _ in range(TRAIN_PER_STEP):
            agent.train_step()

        state          = next_state
        episode_reward += reward
        steps          += 1

    env.stop()

    # ── Book-keeping ──────────────────────────────────────────────────────
    episode += 1
    agent.decay_epsilon()
    agent.step_scheduler()

    # Tell env the result so curriculum can auto-advance
    env.record_episode_result(reached_goal)

    recent_rewards.append(episode_reward)
    recent_success.append(int(reached_goal))
    recent_wp_hit.append(int(reached_wp))

    if len(recent_rewards) > LOG_INTERVAL:
        recent_rewards.pop(0)
        recent_success.pop(0)
        recent_wp_hit.pop(0)

    # ── Logging ───────────────────────────────────────────────────────────
    if episode % LOG_INTERVAL == 0:
        avg_r   = sum(recent_rewards) / len(recent_rewards)
        success = sum(recent_success) / len(recent_success) * 100
        wp_rate = sum(recent_wp_hit)  / len(recent_wp_hit)  * 100

        print(
            f"[Stage {env.get_stage()}] "
            f"Ep {episode:>6,} | "
            f"AvgReward {avg_r:>8.1f} | "
            f"Success {success:>5.1f}% | "
            f"WP Hit {wp_rate:>5.1f}% | "
            f"ε {agent.epsilon:.3f} | "
            f"Steps {steps}"
        )

        # Best model tracking
        if avg_r > best_avg:
            best_avg   = avg_r
            no_improve = 0
            agent.save(BEST_MODEL_PATH, episode)
            print(f"  ↑ New best avg reward: {best_avg:.1f} — saved to {BEST_MODEL_PATH}")
        else:
            no_improve += LOG_INTERVAL

        # Early stopping (only in final stage — don't stop during curriculum)
        if env.get_stage() == 3 and no_improve >= PATIENCE:
            print(f"\n[INFO] No improvement for {PATIENCE} episodes — training complete.")
            agent.save(CHECKPOINT_PATH, episode)
            break

    # ── Checkpoint ────────────────────────────────────────────────────────
    if episode % SAVE_INTERVAL == 0:
        agent.save(CHECKPOINT_PATH, episode)
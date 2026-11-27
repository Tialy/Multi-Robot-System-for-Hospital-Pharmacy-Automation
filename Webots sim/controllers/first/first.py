#!/home/ganesh/webots_projects/1st_rl/controllers/generic/rl_env/bin/python
"""
Main training loop for TurtleBot3 DQN goal-reaching task.
One Webots controller step is managed here; env.step() handles physics internally.
"""

import signal
import sys

from env import WebotsNavEnv
from dqn_agent import DQNAgent

# ── Config ────────────────────────────────────────────────────────────────────
CHECKPOINT_PATH = "dqn_checkpoint.pth"
SAVE_INTERVAL   = 100     # save every N episodes
LOG_INTERVAL    = 10      # print stats every N episodes
TRAIN_PER_STEP  = 2       # gradient updates per env step

# ── Init ──────────────────────────────────────────────────────────────────────
env   = WebotsNavEnv()
agent = DQNAgent(state_dim=3, action_dim=3)
episode = agent.load(CHECKPOINT_PATH)

# ── Graceful shutdown ─────────────────────────────────────────────────────────
def save_on_exit(sig, frame):
    print("\n[INFO] Interrupt received — saving checkpoint …")
    agent.save(CHECKPOINT_PATH, episode)
    sys.exit(0)

signal.signal(signal.SIGINT,  save_on_exit)
signal.signal(signal.SIGTERM, save_on_exit)

# ── Running stats (last LOG_INTERVAL episodes) ────────────────────────────────
recent_rewards = []
recent_success = []   # 1 if goal reached, 0 otherwise

# ── Main loop ─────────────────────────────────────────────────────────────────
while env.robot.step(env.timestep) != -1:

    state          = env.reset()
    done           = False
    episode_reward = 0.0
    steps          = 0
    reached_goal   = False

    # ── Episode ───────────────────────────────────────────────────────────
    while not done:
        # Webots needs at least one step() call per control loop
        if env.robot.step(env.timestep) == -1:
            break

        action                   = agent.select_action(state)
        next_state, reward, done = env.step(action)

        agent.store(state, action, reward, next_state, done)

        for _ in range(TRAIN_PER_STEP):
            agent.train_step()

        state          = next_state
        episode_reward += reward
        steps          += 1

        if done and reward > 50:     # goal bonus was awarded → success
            reached_goal = True

    # Stop wheels between episodes
    env.stop()

    # ── Book-keeping ──────────────────────────────────────────────────────
    episode += 1
    agent.decay_epsilon()           # ε decays once per episode

    recent_rewards.append(episode_reward)
    recent_success.append(int(reached_goal))

    # Keep only last LOG_INTERVAL entries
    if len(recent_rewards) > LOG_INTERVAL:
        recent_rewards.pop(0)
        recent_success.pop(0)

    # ── Logging ───────────────────────────────────────────────────────────
    if episode % LOG_INTERVAL == 0:
        avg_r    = sum(recent_rewards) / len(recent_rewards)
        success  = sum(recent_success) / len(recent_success) * 100
        print(
            f"Ep {episode:>6,} | "
            f"AvgReward {avg_r:>8.1f} | "
            f"Success {success:>5.1f}% | "
            f"ε {agent.epsilon:.3f} | "
            f"Steps {steps}"
        )

    # ── Checkpoint ────────────────────────────────────────────────────────
    if episode % SAVE_INTERVAL == 0:
        agent.save(CHECKPOINT_PATH, episode)

# Lab 4 · Environment and Reward in Reinforcement Learning

Roaa Waleed Ahmed · Student ID **2300124**

Ain Shams University · Selected Topics in Robotics & AI · Fall 2026

Student report by Roaa Waleed Ahmed. [PDF](Lab_4_Report_Roaa_Waleed_Ahmed.pdf) · [Editable Word document](Lab_4_Report_Roaa_Waleed_Ahmed.docx)

| Personal parameter | Value |
|---|---:|
| Tens digit, a | 2 |
| Units digit, b | 4 |
| Seed, s | 0124 (numeric seed 124) |
| Steps per episode, 200 + 20a | 240 |
| Action sample time, Tₛ | 0.05 s |
| Model stop time, T𝒻 | 20 s |
| Episode duration, NTₛ | 12 s |
| Initial angle range, ±(10 + b) | ±14° |

## Task 1 · Simulink environment

![Simulink model showing the RL Agent, action saturation, plant, observations, reward, and isdone](results/simulink_model.png)

The **RL Agent** sends a commanded torque through **Torque Saturation**, which clips it to ±2 N·m. **Pendulum Dynamics** integrates the resulting acceleration to obtain angular velocity and angle. **Observations** sends the three-element state encoding back to the agent. **Reward** evaluates the current state and the torque that produced it. A one-sample **Previous Torque** delay aligns the effort cost with the transition and breaks the direct feedback path from the current action to the current reward. The **isdone** subsystem signals the 20 s model time limit. During the lab runs, `MaxSteps = 240` ends each episode at 12 s.

### Equation of motion

The pendulum is a point mass on a massless rod with viscous damping at a fixed pivot. The angle θ is zero when upright, and positive torque increases it.

```text
θ̇ = ω
Jω̇ = τ_applied + m g l sin(θ) − cω
J = m l²
τ_applied = clip(τ_command, −2, 2) N·m
```

The gravity block adds `m g l sin(θ)`, so a small positive angle produces positive gravitational acceleration away from upright. The damping block subtracts `cω`. The net torque passes through the `1/J` gain and two integrators. Simulink integrates the plant with fixed-step fourth-order Runge–Kutta at 0.005 s. The agent updates every 0.05 s, with the commanded torque held between decisions.

[Open the plant block diagram](results/simulink_dynamics.png)

### Model workspace

| Variable | Value and purpose |
|---|---|
| `m` | 1 kg, bob mass |
| `l` | 0.5 m, pivot-to-bob length |
| `g` | 9.81 m/s², gravity |
| `J` | 0.25 kg·m², inertia at the pivot |
| `c` | 0.15 N·m·s/rad, viscous damping |
| `theta0` | First seeded angle converted to radians by default. The reset function sets the angle for each episode. |
| `omega0` | 0 rad/s |
| `torqueMax` | 2 N·m, symmetric saturation bound |
| `Ts`, `Tf`, `integrationStep` | 0.05 s, 20 s, 0.005 s |
| `speedWeight`, `torqueWeight` | 0.015 per (rad/s)², 0.05 per (N·m)² |
| `bonusWeight`, `bonusAngle` | 0.25 and 5° (stored as radians) |
| `randomAgent` | Uniform torque agent with a separate random stream seeded at 125 |

The observation specification is `rlNumericSpec([3 1])`, named `observations`. Its elements `[sin(θ); cos(θ); ω]` vary continuously. The sine and cosine stay continuous when the angle wraps at ±π, and together they identify orientation modulo a turn. The wrapped angle shown in Task 2 is reconstructed using `atan2(sin(θ), cos(θ))`. The action specification is a finite set named `torque` because the controller can only command −2, 0, or +2 N·m.

`runLab4` creates the environment with `rlSimulinkEnv`. It draws the five initial angles with a local Mersenne Twister stream seeded at 124. Before each episode, `ResetFcn` passes that episode's `theta0` in radians to the model workspace through `Simulink.SimulationInput`. The screenshot below is from the first of the same five episodes used in Task 2.

![Pendulum animation frame from the first random-agent episode](results/pendulum_animation_frame.png)

## Task 2 · Reward and random-policy evaluation

The reward for the transition ending at sample k is

```text
rₖ = (1 + cos θₖ)/2 − 0.015 ωₖ² − 0.05 τₖ₋₁² + 0.25 B(θₖ)
B(θ) = clip((cos θ − cos 5°)/(1 − cos 5°), 0, 1)
```

| Term | Effect |
|---|---|
| Upright score | Ranges from 1 upright through 0.5 horizontal to 0 hanging down. |
| Speed cost | A speed of 5 rad/s costs 0.375. This favors coming to rest near upright. |
| Torque cost | A ±2 N·m action costs 0.20 for the corresponding transition. Zero torque has zero effort cost. |
| 5° bonus | Adds up to 0.25 at upright and tapers continuously to zero at ±5°. |

The maximum possible reward is **1.25** when the pendulum is upright and still and the preceding action was zero. A fast fall can produce a negative reward from the speed cost, especially while the pendulum is near the bottom. The random agent ignores the observation and samples each torque with probability 1/3 at every action step. It performs no updates. Falls continue to the episode step limit so the traces include the response after a fall.

### Episode results

Return is the undiscounted sum of all 240 transition rewards. First fall is the first sampled time with a wrapped angle magnitude greater than 90°.

| Episode | Start angle (°) | Steps | Return | First fall (s) |
|---:|---:|---:|---:|---:|
| 1 | −11.0302 | 240 | −26.5196 | 0.60 |
| 2 | +6.8732 | 240 | −16.8496 | 0.65 |
| 3 | +2.0248 | 240 | −7.2050 | 1.40 |
| 4 | −1.1692 | 240 | −17.5717 | 0.75 |
| 5 | −3.2282 | 240 | −21.7605 | 0.85 |

The reward peaked in the first 0.20 s in every episode. Episode 3 reached the overall maximum of **1.2483** at 0.20 s with an angle of −0.17°, a speed of 0.30 rad/s, and zero preceding torque. Its trajectory stayed within 90° of upright until 1.40 s and had the highest return of the five runs.

Every episode reached its lowest reward 0.15–0.20 s after the first fall, when the bob was moving quickly near the bottom. The overall minimum was **−1.5110** in episode 2 at 0.85 s. At that point the angle was −169.17°, angular velocity was +9.38 rad/s, and the preceding torque was +2 N·m. The cosine-based score was close to zero and the speed penalty accounted for most of the drop. The reward then rose as the speed fell, while the cosine term kept the score low near the hanging configuration. Jumps between ±180° on the angle plot are the wrap in `atan2`.

Across the five runs, the agent selected −2 N·m 384 times, zero torque 411 times, and +2 N·m 405 times. All five episodes used distinct sampled torque sequences.

An independent RK4 check initialized each of the 1,200 transitions from its logged angle and angular velocity, then integrated ten 0.005 s steps with the logged torque held constant. The largest absolute discrepancy was below `2 × 10⁻¹⁴` in either wrapped angle (rad) or angular velocity (rad/s).

### Time traces

Each figure overlays the same five episodes. The torque trace holds each action through its sample interval. The MATLAB experience object indexes rewards by transition start. The plot and CSV align each reward with the resulting state, so the first plotted reward is at 0.05 s.

![Reward across the five episodes](results/reward.png)

![Sine of angle across the five episodes](results/sin_theta.png)

![Cosine of angle across the five episodes](results/cos_theta.png)

![Angular velocity across the five episodes](results/angular_velocity.png)

![Angle reconstructed with atan2 across the five episodes](results/wrapped_angle.png)

![Commanded torque across the five episodes](results/action.png)

## Reproduce the results

Run from the repository directory in MATLAB R2025b with Simulink and Reinforcement Learning Toolbox.

```matlab
summary = runLab4();
open_system('lab4Pendulum')
data = load(fullfile('results','lab4_results.mat'));
animatePendulum(data.samples(data.samples.Episode == 1,:), data.cfg.plant.l)
```

[`lab4Pendulum.slx`](lab4Pendulum.slx) is the editable model. [`buildLab4Model.m`](buildLab4Model.m) rebuilds it and [`runLab4.m`](runLab4.m) runs the experiment. Each run checks the reset angles, zero starting speeds, step count, time grid, torque set, trigonometric observations, and agreement between logged rewards and the documented formula. The full data are available in [samples.csv](results/samples.csv), [episode_summary.csv](results/episode_summary.csv), and [lab4_results.mat](results/lab4_results.mat). In the sample CSV, the initial state's reward and the terminal state's next action are undefined because they fall outside the recorded transitions.

### References

- Ain Shams University, Faculty of Engineering. *Lab Report (4), Env and Reward in RL*, Fall 2026.
- MathWorks. [`rlSimulinkEnv` and model-workspace resets](https://www.mathworks.com/help/reinforcement-learning/ref/rlsimulinkenv.html)
- MathWorks. [Create Custom Reinforcement Learning Agents](https://www.mathworks.com/help/reinforcement-learning/ug/create-custom-agents.html)

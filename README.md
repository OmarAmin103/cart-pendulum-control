# Cart-Pendulum Control

[![tests](https://github.com/OmarAmin103/cart-pendulum-control/actions/workflows/tests.yml/badge.svg)](https://github.com/OmarAmin103/cart-pendulum-control/actions/workflows/tests.yml)

**Move a cart to its target and stop the rod hanging from it.** Cranes face the same problem: the trolley arrives, but the load keeps swinging.

The controller from my course project watched only the cart, and needed 15.9 seconds to finish the whole job: cart in place, rod still. Making it react to the rod as well, with one small retune, cuts that to **1.6 seconds**. The best standard controller a wide search could find needs 3.4. All results are from simulation.

This began as my university course project in June 2026. I extended it in December with Claude, an AI assistant.

### [▶ Try the live demo](https://omaramin103.github.io/cart-pendulum-control/)

Move the target, push the rod and change the settings yourself. It runs in the browser.

![Two simulated carts side by side. Both reach the target at the same speed, but only the rod with swing damping goes still quickly.](media/demo.gif)

First both carts move 20 cm, then both rods are pushed.

## The result

| Moving the cart 20 cm | Original PID | Fast PID | Gentle PID | Swing damping |
|---|---:|---:|---:|---:|
| **Cart in place and rod still** | 15.9 s | 10.0 s | 3.4 s | **1.6 s** |
| Cart in place | 4.9 s | 1.2 s | 3.4 s | 1.2 s |
| Largest rod angle | 9.2° | 8.9° | **1.1°** | 6.5° |
| Largest motor force | 18 N | 10 N | **2 N** | 20 N |

- **Original PID** is the hand-tuned one from the course project.
- **Fast PID** arrives as quickly as swing damping, and stops the rod as soon as a plain PID can at that speed.
- **Gentle PID** finishes the whole job sooner than any other plain PID in the search.

When the target jumps, a plain PID has to choose. It can arrive fast and leave the rod swinging, or it can creep. Swing damping arrives fast and stops the rod, but it uses more force.

![Rod angle and cart position over time for the fast PID, the gentle PID and swing damping](media/comparison.png)

"In place" means within 2% of the target. "Still" means within 0.5° of straight down. With a stricter 1% band the times are 10.0, 7.8 and 3.9 seconds, so the order is the same.

## The problem and the fix

A motor pushes a cart along a rail. A spring pulls it back, and a loose rod hangs from it. The standard controller for this, called PID, watches only the cart. So once the cart is on target it doesn't know the rod is still moving.

The fix is to measure the rod's angle as well and make the cart follow the rod. When the rod swings right, the cart moves a little to the right too, which takes the energy out of the swing. It ignores anything beyond about 15°.

## Is the comparison fair?

The first version wasn't, as a review pointed out. It compared swing damping with the original PID only, which was easy to beat. So `scripts/tune_pid.py` now searches for the strongest plain PIDs, with up to 20 N of force and 5% overshoot allowed. Those are the fast and gentle ones above, to within a few percent.

Swing damping's own gains didn't go through a search. Better ones exist: Kp 150, Ki 30, Kd 90 and Kθ 80 finish in 1.2 seconds with 15 N. So the comparison doesn't lean its way.

To check that the new term makes the difference, it was also added to the original gains with nothing else changed. The whole job then took 3.7 seconds instead of 15.9.

## What happens when the machine changes?

The rod, cart and spring were changed one at a time, with every gain kept the same. Swing damping finished first in all eight cases.

| Cart in place and rod still after | Fast PID | Gentle PID | Swing damping |
|---|---:|---:|---:|
| Rod half as heavy | 20.4 s | 4.6 s | **2.1 s** |
| Rod twice as heavy | 5.3 s | 7.7 s | **1.5 s** |
| Rod 30% shorter | 9.7 s | 4.2 s | **1.6 s** |
| Rod 50% longer | 11.7 s | 4.5 s | **3.1 s** |
| Cart 20% lighter | 8.9 s | 3.7 s | **1.7 s** |
| Cart 30% heavier | 13.3 s | 8.0 s | **2.4 s** |
| Spring 30% softer | 10.5 s | 9.3 s | **5.5 s** |
| Spring 30% stiffer | 10.0 s | 7.9 s | **1.9 s** |

## The trade-offs

- **The cart gives way.** If something hits the rod once everything has settled, hard enough to swing it about 25° (2.6 rad/s), everything is still again in 3.7 seconds, against 14 for the fast PID and 29 for the gentle one. But the cart moves up to 7.6 cm off target, against 2.6 and 5.4 cm.
- **It uses more force.** Softer gains (Kp 100, Ki 23, Kd 83 and Kθ 140) finish in 1.8 seconds with 10 N, the same force as the fast PID. But then the cart moves up to 14 cm when the rod is hit.
- **It needs a quick motor.** If the motor reacts 0.08 seconds late, it still works. At 0.1 seconds it goes unstable, while the plain PIDs keep working.
- **There's another way.** Crane engineers call it input shaping: move the target in two well-timed steps. That gets the fast PID to 1.7 seconds with only 5.5 N. But the timing suits one rod. With a 50% longer rod it takes 7.7 seconds, against 3.1, and it can't react to a push.
- **It needs a limit.** The first version lost control when the rod was pushed several times quickly. The term is now capped at about 15° of swing, so it recovers. After five or more quick pushes that takes 10 to 14 seconds, no better than the fast PID.

## Run it

```bash
git clone https://github.com/OmarAmin103/cart-pendulum-control
cd cart-pendulum-control
pip install -r requirements.txt   # Python 3.10 or newer
python -m scripts.report        # the numbers on this page
python -m scripts.make_charts   # the charts
python -m scripts.tune_pid      # the PID search, takes about 4 minutes
python -m pytest                # 34 checks (some need Node.js or Chrome)
```

| Folder | What's inside |
|---|---|
| `docs/` | The live demo |
| `cartpend/` | Python model, controllers and measurements |
| `scripts/` | The report, the charts and the PID search |
| `matlab/` | The original course script, which also builds a Simulink model |
| `tests/` | Checks on the physics, the results and the demo |

## Technical details

<details>
<summary>The controllers</summary>

The new term is Kθ·sin θ, where θ is the rod's angle:

```
u = Kp·e + Ki·∫e dt − Kd·v + Kθ·sin θ
```

| | Kp | Ki | Kd | Kθ |
|---|---:|---:|---:|---:|
| Original PID | 180 | 40 | 120 | – |
| Fast PID | 98 | 35 | 58 | – |
| Gentle PID | 6.5 | 11.7 | 21.4 | – |
| Swing damping | 200 | 40 | 120 | 100 |
</details>

<details>
<summary>Equations of motion</summary>

The equations come from the Lagrange–Euler method and are kept fully nonlinear:

$$(M+m)\ddot{x}+\tfrac{ml}{2}\cos\theta\,\ddot\theta-\tfrac{ml}{2}\sin\theta\,\dot\theta^2+\mu\dot{x}+kx=F$$

$$\tfrac{ml}{2}\cos\theta\,\ddot{x}+\tfrac{ml^2}{3}\ddot\theta+\tfrac{mgl}{2}\sin\theta=0$$

M = 5 kg, m = 1 kg, l = 0.5 m, k = 10 N/m, μ = 0.7 N·s/m, and a rack-and-pinion motor with F = 0.5·u.
</details>

<details>
<summary>What each PID gain does</summary>

- **Kp is the pull towards the target.** At 60 the cart is slow and drifts past it.
- **Ki removes the leftover error.** At 0 the spring holds the cart 2 cm short.
- **Kd is the brake.** At 0 the cart never settles.

![Step responses for different values of Kp, Ki and Kd, starting from the original gains](media/gain_study.png)
</details>

<details>
<summary>A note on the MATLAB script</summary>

The script solves the equations with `ode45` and also builds a Simulink model. The Simulink PID block takes the derivative of the error, while `ode45` and the Python model take it from the cart's speed. Expect a sharper kick at the start in Simulink.
</details>

## Limits

This is a simulation with perfect sensors, no friction in the rod's pivot and no limit on the motor's force. A real machine would need the angle signal filtered and the gains tuned again.

## How it was made

This began as my PID course project at Universiti Teknologi Malaysia. That report ended with an open problem: the rod kept swinging. In December 2026 I came back to it with Claude, an AI assistant, to solve that and to turn the project into something anyone can try.

Claude proposed the extra term, wrote most of the code in this repository and ran the analysis. I set the goals and decided what to publish. I also had it checked over several rounds by AI reviewers in different roles, such as a control engineer, a tester and an accessibility specialist. They showed that my first comparison was unfair and that fast pushes could make it lose control. I had the comparison redone and the controller limited.

**Omar Amin** · [LinkedIn](https://www.linkedin.com/in/omar-amin-990b91358)

# Semi-Active Quarter-Car Suspension Control Using Skyhook Strategy
**Author:** SATHIVADA LEELA ABHIJNA| **Program Target:** M.Sc. in Automation and Control Engineering, Politecnico di Milano  
**Tools:** MATLAB (ODE45 Numerical Integration, Frequency-Domain Bode Analysis)  
**Repository:** `github.com/abhijnals123/quarter-_car_skyhook_control`

---

## 1. Objective & Engineering Problem
Conventional passive automotive suspensions rely on fixed spring and damping coefficients, creating an inherent **comfort–handling trade-off**:
* **Soft damping** isolates passengers from high-frequency road harshness but allows excessive body bounce near resonance (~1.2 Hz).
* **Stiff damping** controls body pitch/heave and maintains tire contact but transmits sharp road impacts directly into the cabin.

This project models a **2-Degree-of-Freedom (2-DOF) Quarter-Car Suspension** and implements a **Semi-Active Skyhook Damping Controller** that dynamically modulates damping resistance in real time to suppress sprung-mass resonance without sacrificing road isolation.

---

## 2. Mathematical Modeling (Time & Laplace Domains)

### 2.1 Coupled Equations of Motion
Applying Newton’s Second Law to the sprung mass (car body, $m_s$) and unsprung mass (wheel assembly, $m_u$) excited by a road disturbance $z_r(t)$:

$$m_s \ddot{z}_s + c_s(t)(\dot{z}_s - \dot{z}_u) + k_s(z_s - z_u) = 0$$

$$m_u \ddot{z}_u - c_s(t)(\dot{z}_s - \dot{z}_u) - k_s(z_s - z_u) + k_t(z_u - z_r) = 0$$

### 2.2 Laplace Transfer Function (Linearized Baseline)
Taking the Laplace transform under zero initial conditions ($s = j\omega$) yields the road-to-body displacement transfer function used for frequency-domain stability and resonance analysis:

$$\frac{Z_s(s)}{Z_r(s)} = \frac{k_t (c_s s + k_s)}{(m_s s^2 + c_s s + k_s)(m_u s^2 + c_s s + k_s + k_t) - (c_s s + k_s)^2}$$

### 2.3 Two-State Skyhook Control Law
The ideal Skyhook concept attaches a virtual damper between the sprung mass and an inertial sky reference ($-c_{\text{sky}}\dot{z}_s$). Because a physical semi-active damper only dissipates energy proportional to suspension deflection velocity ($\dot{z}_s - \dot{z}_u$), the controller switches between stiff ($c_{\max}$) and soft ($c_{\min}$) states according to:

$$c_s(t) = \begin{cases} c_{\max} & \text{if } \dot{z}_s (\dot{z}_s - \dot{z}_u) > 0 \\ c_{\min} & \text{if } \dot{z}_s (\dot{z}_s - \dot{z}_u) \le 0 \end{cases}$$

---

## 3. Simulation Parameters

| Parameter | Symbol | Value | Unit |
| :--- | :---: | :---: | :---: |
| Sprung Mass (1/4 Vehicle Body) | $m_s$ | 250 | kg |
| Unsprung Mass (Wheel & Tire) | $m_u$ | 35 | kg |
| Suspension Spring Stiffness | $k_s$ | 16,000 | N/m |
| Tire Vertical Stiffness | $k_t$ | 160,000 | N/m |
| Passive Baseline Damping | $c_{\text{passive}}$ | 1,200 | N⋅s/m |
| Skyhook Minimum Damping (Soft) | $c_{\min}$ | 400 | N⋅s/m |
| Skyhook Maximum Damping (Stiff) | $c_{\max}$ | 3,000 | N⋅s/m |

---

## 4. Quantitative Results & Performance Comparison

Both models were simulated in MATLAB (`ode45`, 4.0 s duration) under a **5 cm step curb input** ($t = 0.5\text{ s}$) and a **2 Hz continuous sinusoidal road profile**:

| Evaluation Metric | Passive Suspension | Semi-Active Skyhook | Improvement / Trade-Off |
| :--- | :---: | :---: | :---: |
| **Peak Body Overshoot (5 cm Step)** | 2.56 cm | 0.15 cm | **-94.1% (Eliminates bounce)** |
| **RMS Body Acceleration (5 cm Step)** | 1.121 m/s² | 1.028 m/s² | **-8.4% (Higher ride comfort)** |
| **RMS Body Acceleration (2 Hz Road)** | 1.695 m/s² | 1.406 m/s² | **-17.1% (Resonance suppression)** |
| **RMS Dynamic Tire Deflection (Step)** | 0.339 cm | 0.394 cm | +16.4% (Expected pure-Skyhook trade-off) |

---

## 5. Visual Analysis

### Figure 1: Time-Domain Response (Displacement, Acceleration & Tire Deflection)
![Time-Domain Response](Figure%20_1_Time_Domain.png.png)
* **Engineering Interpretation:** Upon encountering the 5 cm step disturbance at $t = 0.5\text{ s}$, the passive system exhibits pronounced underdamped oscillation (2.56 cm overshoot) before settling. The Skyhook controller engages $c_{\max}$ during upward body excursion to arrest overshoot immediately, while switching to $c_{\min}$ during initial wheel impact to reduce peak vertical cabin acceleration.

### Figure 2: Laplace Frequency-Domain Response (Bode Magnitude Plot)
![Laplace Bode Plot](Figure%20_2_Bode_Plot.png.png)
* **Engineering Interpretation:** The Bode magnitude diagram highlights two characteristic modes: the **sprung-mass bounce mode** near $\omega \approx 8\text{ rad/s}$ ($\approx 1.2\text{ Hz}$) and the **unsprung wheel-hop mode** near $\omega \approx 70\text{ rad/s}$ ($\approx 11\text{ Hz}$). High damping ($c_{\max}$) attenuates the primary body resonance peak, whereas low damping ($c_{\min}$) minimizes vibration transmissibility in the mid-frequency isolation band (20–50 rad/s).

---

## 6. Future Extensions
* **Hybrid Skyhook–Groundhook Control:** Incorporating unsprung-mass velocity feedback ($\dot{z}_u$) to damp the 11 Hz wheel-hop mode and minimize dynamic tire deflection.
* **Kalman Filter State Estimation:** Estimating unmeasured suspension velocities from low-cost chassis accelerometers for hardware-in-the-loop (HIL) implementation.


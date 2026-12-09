# About
This is my custom repository that links up ArduPilot SITL + a 6DoF model of the Rascal 110 aircraft. Only that is supported for now. Might add more aircrafts later. The aerodynamic data of the Rascal 110 is from JSBSim and the DATCOM files from the thesis of [1]. 

The ground effect model is from multiple sources [2][3][4] which all help in improving the longitudinal aerodynamic model using the Lifting line theory and wind tunnel testing data. They describe the change in CL, CDi, change in Downwash - for a conventional tail, T-Tail aircraft are immune to this as seen by [4]. The same model is being used by Waterfly Technologies, my previous company. But even though the plane is relatively stable in Ground effect, the performance suffers as it requires a higher airspeed at the tail for similar effectiveness. It also causes a lot of structural issues

The ArduPilot + Simulink setup was achieved by official Ardupilot documentation and the coding with their GitHub links for MAVLink and UDP communication formats. Claude was used to generate the code for the parts I didn't understand (Only the MAVLink + Python Connection. The rest was written by me)

# INDI Control Law
This is just a control law but the core is still a PI Controller. So the only change is the control law with the compromise on having better sensors and actuators. This is the key sacrifice in INDI control law when compared to a black-box PID Controller. 
The derivation of the controller is written below

## Incremental Nonlinear Dynamic Inversion (INDI)

### Model and controlled outputs

The longitudinal aircraft model is control-affine:

```math
\dot{\mathbf{x}} = \mathbf{f}(\mathbf{x}) + \mathbf{G}(\mathbf{x})\,\mathbf{u},
\qquad
\mathbf{x} = \begin{bmatrix} V & \alpha & q & \theta & h \end{bmatrix}^{\top},
\qquad
\mathbf{u} = \begin{bmatrix} \delta_e & \delta_T \end{bmatrix}^{\top}
```

INDI controls pitch rate and airspeed. The remaining three states are the internal dynamics:

```math
\boldsymbol{\xi} = \begin{bmatrix} q \\ V \end{bmatrix},
\qquad
\boldsymbol{\eta} = \begin{bmatrix} \alpha \\ \theta \\ h \end{bmatrix}
```

### Output dynamics

Both outputs have relative degree one, so the inputs appear in their first derivative:

```math
\dot{\boldsymbol{\xi}} = \boldsymbol{\alpha}(\mathbf{x}) + \boldsymbol{\beta}(\mathbf{x})\,\mathbf{u}
```

The drift vector is

```math
\boldsymbol{\alpha}(\mathbf{x}) =
\begin{bmatrix}
\dfrac{q_\infty S \bar{c}\, C_m^0}{I_{yy}} \\[8pt]
-\dfrac{q_\infty S\, C_D^0}{m} - g\sin(\theta-\alpha)
\end{bmatrix}
```

and the control effectiveness matrix is

```math
\boldsymbol{\beta}(\mathbf{x}) =
\begin{bmatrix}
\dfrac{q_\infty S \bar{c}\, C_{m\delta_e}}{I_{yy}} & \dfrac{z_T T_{\max}}{I_{yy}} \\[8pt]
-\dfrac{q_\infty S\, C_{D\delta_e}}{m} & \dfrac{T_{\max}\cos\alpha}{m}
\end{bmatrix}
```

Bold $`\boldsymbol{\alpha}(\mathbf{x})`$ and $`\boldsymbol{\beta}(\mathbf{x})`$ are functions, not the angles. $`q_\infty`$ is the dynamic pressure, $`S`$ the wing area, $`\bar{c}`$ the mean chord, $`z_T`$ the thrust-line offset and $`T_{\max}`$ the maximum thrust. The superscript 0 marks the part of a coefficient that does not depend on the inputs.

### Virtual control

The virtual control $`\mathbf{v}`$ is the desired output derivative. It comes from two PI controllers acting on the tracking error:

```math
\mathbf{e} = \boldsymbol{\xi} - \boldsymbol{\xi}_{\mathrm{ref}},
\qquad
\dot{\mathbf{e}}_I = \mathbf{e},
\qquad
\mathbf{v} = \dot{\boldsymbol{\xi}}_{\mathrm{ref}} - K_P\,\mathbf{e} - K_I\,\mathbf{e}_I
```

with $`K_P = \mathrm{diag}(k_{pq},\, k_{pV})`$ and $`K_I = \mathrm{diag}(k_{iq},\, k_{iV})`$. For a constant reference the first term is zero.

Stack the errors as $`\mathbf{z} = \begin{bmatrix} e_q & e_{q,I} & e_V & e_{V,I} \end{bmatrix}^{\top}`$. If the inversion is exact, so that $`\dot{\boldsymbol{\xi}} = \mathbf{v}`$, the error dynamics are

```math
\dot{\mathbf{z}} = (A_c - B_c K)\,\mathbf{z}
```

```math
A_c =
\begin{bmatrix}
0 & 0 & 0 & 0 \\
1 & 0 & 0 & 0 \\
0 & 0 & 0 & 0 \\
0 & 0 & 1 & 0
\end{bmatrix},
\qquad
B_c =
\begin{bmatrix}
1 & 0 \\
0 & 0 \\
0 & 1 \\
0 & 0
\end{bmatrix},
\qquad
K =
\begin{bmatrix}
k_{pq} & k_{iq} & 0 & 0 \\
0 & 0 & k_{pV} & k_{iV}
\end{bmatrix}
```

The gains are chosen so that $`A_c - B_c K`$ is Hurwitz. Any positive gains do this.

### Incremental form

Expand the output dynamics about the previous sample $`(\mathbf{x}_0, \mathbf{u}_0)`$:

```math
\dot{\boldsymbol{\xi}}
= \dot{\boldsymbol{\xi}}_0
+ \left.\frac{\partial\left[\boldsymbol{\alpha}(\mathbf{x}) + \boldsymbol{\beta}(\mathbf{x})\,\mathbf{u}\right]}{\partial\mathbf{x}}\right|_0 \Delta\mathbf{x}
+ \boldsymbol{\beta}(\mathbf{x}_0)\,\Delta\mathbf{u}
+ \text{higher-order terms}
```

where $`\dot{\boldsymbol{\xi}}_0 = \boldsymbol{\alpha}(\mathbf{x}_0) + \boldsymbol{\beta}(\mathbf{x}_0)\,\mathbf{u}_0`$ is the output derivative at the previous sample. With a small sample time the state changes little between samples, so the $`\Delta\mathbf{x}`$ term and the higher-order terms are lumped into a residual $`\boldsymbol{\delta}`$:

```math
\dot{\boldsymbol{\xi}} = \dot{\boldsymbol{\xi}}_0 + \boldsymbol{\beta}(\mathbf{x}_0)\,\Delta\mathbf{u} + \boldsymbol{\delta}
```

The drift $`\boldsymbol{\alpha}(\mathbf{x})`$ no longer appears. Its effect is contained in the measured $`\dot{\boldsymbol{\xi}}_0`$, which is why INDI needs the control effectiveness but not the rest of the aerodynamic model.

### Control law

Setting $`\dot{\boldsymbol{\xi}} = \mathbf{v}`$ and neglecting $`\boldsymbol{\delta}`$ gives the increment, which is added to the previous input:

```math
\boxed{\;
\Delta\mathbf{u}_k = \hat{\boldsymbol{\beta}}_{k-1}^{-1}\left(\mathbf{v}_k - \dot{\boldsymbol{\xi}}_{k-1}\right),
\qquad
\mathbf{u}_k = \mathbf{u}_{k-1} + \Delta\mathbf{u}_k
\;}
```

Here $`\hat{\boldsymbol{\beta}}`$ is the on-board estimate of $`\boldsymbol{\beta}`$, $`\dot{\boldsymbol{\xi}}_{k-1}`$ holds the measured pitch and airspeed accelerations, and $`\mathbf{u}_{k-1}`$ holds the previous elevator and throttle positions.

The law needs $`\boldsymbol{\beta}`$ to be invertible:

```math
\det\boldsymbol{\beta}
= \frac{q_\infty S\, T_{\max}}{m\, I_{yy}}
\left(\bar{c}\, C_{m\delta_e}\cos\alpha + z_T\, C_{D\delta_e}\right) \neq 0
```

```math
\boldsymbol{\beta}^{-1} = \frac{1}{\det\boldsymbol{\beta}}
\begin{bmatrix}
\dfrac{T_{\max}\cos\alpha}{m} & -\dfrac{z_T T_{\max}}{I_{yy}} \\[8pt]
\dfrac{q_\infty S\, C_{D\delta_e}}{m} & \dfrac{q_\infty S \bar{c}\, C_{m\delta_e}}{I_{yy}}
\end{bmatrix}
```

### Each control step

1. Read the pitch-rate and airspeed references and form the errors.
2. Compute $`\mathbf{v}`$ from the PI controllers.
3. Read the measured pitch and airspeed accelerations and the current actuator positions.
4. Evaluate $`\hat{\boldsymbol{\beta}}`$ at the current state.
5. Compute $`\Delta\mathbf{u}`$ and add it to the previous inputs.
# Simulink Progress Pictures
Just few pics of the Simulink Model development. A sort of version control if you will. Cause I dont know if Git can track Simulink Model changes perfectly
## 14th November, 2026
<img width="1341" height="418" alt="image" src="https://github.com/user-attachments/assets/dd6dd442-c214-41b7-9c10-156c7fbe5550" />

## 18th November, 2026
<img width="1333" height="670" alt="image" src="https://github.com/user-attachments/assets/e7baa566-999a-42ab-b529-40fad47c52af" />
<img width="1244" height="655" alt="image" src="https://github.com/user-attachments/assets/304c9e23-699f-4f67-b594-13440e19f048" />
<img width="1262" height="528" alt="image" src="https://github.com/user-attachments/assets/a647d837-866a-4607-84ae-b446ca596206" />
<img width="746" height="462" alt="image" src="https://github.com/user-attachments/assets/5874c8db-b0f9-4faf-b449-3b9f0df4066a" />
<img width="1331" height="634" alt="image" src="https://github.com/user-attachments/assets/88795386-4a28-4f3e-9067-9b84d16baa8e" />
<img width="1331" height="634" alt="image" src="https://github.com/user-attachments/assets/244ad48a-d0ed-406b-a0ba-9295f87ba92e" />

## 19th November, 2026
Working FBWA Model 
<img width="1086" height="907" alt="image" src="https://github.com/user-attachments/assets/d27cd6de-fa64-47ba-bbfe-395c9b3f4e06" />
<img width="832" height="517" alt="Screenshot from 2026-11-20 04-12-54" src="https://github.com/user-attachments/assets/752a0f6a-66dd-4333-becc-a76df9fb5909" />
<img width="1332" height="672" alt="image" src="https://github.com/user-attachments/assets/82552a6b-065b-4f36-b750-29ee94ba4ce1" />

## 21st November, 2026
<img width="582" height="316" alt="image" src="https://github.com/user-attachments/assets/fe4a50ca-2a17-47c7-83b1-76f63f272fe5" />
<img width="1327" height="654" alt="image" src="https://github.com/user-attachments/assets/36a61d02-8f20-4c30-ac18-7607d3c3be0e" />

## 22nd November, 2026
<img width="1300" height="637" alt="image" src="https://github.com/user-attachments/assets/60a23dba-4314-42d8-8288-0b3352717b59" />
<img width="1321" height="639" alt="image" src="https://github.com/user-attachments/assets/bd050fab-57bc-4d5f-9321-d0d7eda2a287" />
First SITL run with Python!
<img width="1766" height="561" alt="image" src="https://github.com/user-attachments/assets/96b87cc5-9059-4bef-a9a7-20f1faf18ad4" />
MAVLink working as intended
<img width="1458" height="835" alt="Screenshot from 2026-11-22 19-50-37" src="https://github.com/user-attachments/assets/e533ab38-4216-4677-a051-a2cb970e74fe" />
<img width="697" height="552" alt="image" src="https://github.com/user-attachments/assets/865bf1e2-1286-4fe7-af6c-d0b23da8ae63" />

## 7th December, 2026
Aerodynamics breakup for Thesis and Ground Effect work - delayed signigicantly!
<img width="1311" height="659" alt="image" src="https://github.com/user-attachments/assets/d673014d-2c7a-40fe-8ddb-f765d8ad79ca" />

## 8th December, 2026
INDI Controller Implementation
<img width="1336" height="784" alt="image" src="https://github.com/user-attachments/assets/9f4777ed-61f9-44e0-93c5-39663ae4295a" />

Cleaner version of Aerodynamics build up
<img width="1180" height="755" alt="image" src="https://github.com/user-attachments/assets/954558d9-2714-4969-9678-b3be1c4bef95" />

## 9th December, 2026
Working INDI Controller Structure
<img width="1324" height="664" alt="Screenshot from 2026-12-08 20-34-28" src="https://github.com/user-attachments/assets/af03e575-98f3-4d6d-b711-5085488d3071" />

# Sources
[1] _"Development of A elopment of Autonomous Unmanned Aerial V onomous Unmanned Aerial Vehicle Platform: ehicle Platform:
Modeling, Simulating, and Flight Testing"_ Nidal M. Jodeh 

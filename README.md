# About
This is my custom repository that links up ArduPilot SITL + a 6DoF model of the Rascal 110 aircraft. Only that is supported for now. Might add more aircrafts later. The aerodynamic data of the Rascal 110 is from JSBSim and the DATCOM files from the thesis of [1]. 

The ground effect model is from multiple sources [2][3][4] which all help in improving the longitudinal aerodynamic model using the Lifting line theory and wind tunnel testing data. They describe the change in CL, CDi, change in Downwash - for a conventional tail, T-Tail aircraft are immune to this as seen by [4]. The same model is being used by Waterfly Technologies, my previous company. But even though the plane is relatively stable in Ground effect, the performance suffers as it requires a higher airspeed at the tail for similar effectiveness. It also causes a lot of structural issues

The ArduPilot + Simulink setup was achieved by official Ardupilot documentation and the coding with their GitHub links for MAVLink and UDP communication formats. Claude was used to generate the code for the parts I didn't understand (Only the MAVLink + Python Connection. The rest was written by me)

# INDI Control Law
This is just a control law but the core is still a PI Controller. So the only change is the control law with the compromise on having better sensors and actuators. This is the key sacrifice in INDI control law when compared to a black-box PID Controller. 
The derivation of the controller is written below

# Incremental Nonlinear Dynamic Inversion (INDI)

## 1. Control-Affine System

Consider the nonlinear aircraft model:

$$
\dot{\mathbf{x}} = \mathbf{f}(\mathbf{x})+\mathbf{G}(\mathbf{x})\mathbf{u}
$$

$$
\mathbf{y}=\mathbf{h}(\mathbf{x})
$$

where the state and control vectors are:

$$
\mathbf{x} =
\begin{bmatrix}
V\\
\alpha\\
q\\
\theta\\
h
\end{bmatrix},
\qquad
\mathbf{u} =
\begin{bmatrix}
\delta_e\\
\delta_T
\end{bmatrix}
$$

The outputs selected for INDI control are pitch rate and airspeed:

$$
\boldsymbol{\xi} =
\begin{bmatrix}
q\\
V
\end{bmatrix}
$$

The remaining states are:

$$
\boldsymbol{\eta} =
\begin{bmatrix}
\alpha\\
\theta\\
h
\end{bmatrix}
$$

The output map is:

$$
\mathbf{y}=\mathbf{h}(\mathbf{x})=
\begin{bmatrix}
0&0&1&0&0\\
1&0&0&0&0
\end{bmatrix}
\mathbf{x}
$$

## 2. Output Dynamics

Extracting the dynamics corresponding to pitch rate and airspeed:

$$
\begin{bmatrix}
\dot q\\
\dot V
\end{bmatrix}
=
\boldsymbol{\alpha}(\mathbf{x})
+
\boldsymbol{\beta}(\mathbf{x})\mathbf{u}
$$

where the drift vector is:

$$
\boldsymbol{\alpha}(\mathbf{x})=
\begin{bmatrix}
\dfrac{q_\infty S c C_m^0}{I_{yy}}
\\[10pt]
-\dfrac{q_\infty S C_D^0}{m}
-g\sin(\theta-\alpha)
\end{bmatrix}
$$

and the control effectiveness matrix is:

$$
\boldsymbol{\beta}(\mathbf{x})=
\begin{bmatrix}
\dfrac{q_\infty S c C_{m\delta_e}}{I_{yy}}
&
\dfrac{z_T T_{\max}}{I_{yy}}
\\[10pt]
-\dfrac{q_\infty S C_{D\delta_e}}{m}
&
\dfrac{T_{\max}\cos\alpha}{m}
\end{bmatrix}
$$

Here, $\boldsymbol{\beta}(\mathbf{x})$ represents the local relationship between changes in the control inputs and changes in the output derivatives.

## 3. Desired Output Dynamics

A virtual control vector $\mathbf{v}$ is introduced to specify the desired output derivatives:

$$
\mathbf{v} =
\begin{bmatrix}
\dot q_{\mathrm{des}}\\
\dot V_{\mathrm{des}}
\end{bmatrix}
$$

The virtual control is generated using two PI controllers.

Define the tracking error:

$$
\mathbf{e} =
\boldsymbol{\xi}-\boldsymbol{\xi}_{\mathrm{ref}}
$$

The integral error is:

$$
\dot{\mathbf{e}}_I=\mathbf{e}
$$

The desired output derivatives are then:

$$
\mathbf{v} =
\dot{\boldsymbol{\xi}}_{\mathrm{ref}}
-
K_P\mathbf{e}
-
K_I\mathbf{e}_I
$$

where:

$$
K_P =
\begin{bmatrix}
k_{pq}&0\\
0&k_{pV}
\end{bmatrix}
$$

$$
K_I =
\begin{bmatrix}
k_{iq}&0\\
0&k_{iV}
\end{bmatrix}
$$

For a constant reference:

$$
\dot{\boldsymbol{\xi}}_{\mathrm{ref}}=0
$$

Therefore:

$$
\mathbf{v}=-K_P\mathbf{e}-K_I\mathbf{e}_I
$$

### Augmented PI State-Space Representation

Define the augmented error state:

$$
\mathbf{z}=
\begin{bmatrix}
e_q\\
e_{q,I}\\
e_V\\
e_{V,I}
\end{bmatrix}
$$

The corresponding state-space representation is:

$$
\dot{\mathbf{z}}
=
A_c\mathbf{z}
+
B_c\left(
\mathbf{v}-\dot{\boldsymbol{\xi}}_{\mathrm{ref}}
\right)
$$

where:

$$
A_c=
\begin{bmatrix}
0&0&0&0\\
1&0&0&0\\
0&0&0&0\\
0&0&1&0
\end{bmatrix}
$$

$$
B_c=
\begin{bmatrix}
1&0\\
0&0\\
0&1\\
0&0
\end{bmatrix}
$$

The feedback gain matrix is:

$$
K=
\begin{bmatrix}
k_{pq}&k_{iq}&0&0\\
0&0&k_{pV}&k_{iV}
\end{bmatrix}
$$

Consequently, the virtual control can be written as:

$$
\mathbf{v}=
\dot{\boldsymbol{\xi}}_{\mathrm{ref}}-K\mathbf{z}
$$

and the nominal augmented closed-loop system becomes:

$$
\dot{\mathbf{z}}=(A_c-B_cK)\mathbf{z}
$$

The PI gains are selected such that $A_c-B_cK$ is Hurwitz.

## 4. Incremental Linearization

Define the output dynamics as:

$$
\dot{\boldsymbol{\xi}}
=
F(\mathbf{x},\mathbf{u})
=
\boldsymbol{\alpha}(\mathbf{x})
+
\boldsymbol{\beta}(\mathbf{x})\mathbf{u}
$$

Consider a nominal operating point $(\mathbf{x}_0,\mathbf{u}_0)$ and small perturbations:

$$
\mathbf{x}=\mathbf{x}_0+\Delta\mathbf{x}
$$

$$
\mathbf{u}=\mathbf{u}_0+\Delta\mathbf{u}
$$

Using a first-order Taylor expansion:

$$
\begin{aligned}
\dot{\boldsymbol{\xi}}
\approx{}&
F(\mathbf{x}_0,\mathbf{u}_0)
\\
&+
\left.
\frac{\partial F}{\partial\mathbf{x}}
\right|_0
\Delta\mathbf{x}
+
\left.
\frac{\partial F}{\partial\mathbf{u}}
\right|_0
\Delta\mathbf{u}
\end{aligned}
$$

Since:

$$
F(\mathbf{x}_0,\mathbf{u}_0)
=
\dot{\boldsymbol{\xi}}_0
$$

and:

$$
\left.
\frac{\partial F}{\partial\mathbf{u}}
\right|_0
=
\boldsymbol{\beta}(\mathbf{x}_0)
$$

we obtain:

$$
\begin{aligned}
\dot{\boldsymbol{\xi}}
={}&
\dot{\boldsymbol{\xi}}_0
+
\left.
\frac{\partial[
\boldsymbol{\alpha}(\mathbf{x})
+
\boldsymbol{\beta}(\mathbf{x})\mathbf{u}
]}{\partial\mathbf{x}}
\right|_0
\Delta\mathbf{x}
\\
&+
\boldsymbol{\beta}(\mathbf{x}_0)\Delta\mathbf{u}
+
O(\|\Delta\mathbf{x},\Delta\mathbf{u}\|^2)
\end{aligned}
$$

For sufficiently small sampling intervals, the state-dependent variation and higher-order terms are treated as a lumped residual $\boldsymbol{\delta}$:

$$
\boxed{
\dot{\boldsymbol{\xi}}
\approx
\dot{\boldsymbol{\xi}}_0
+
\boldsymbol{\beta}(\mathbf{x}_0)\Delta\mathbf{u}
+
\boldsymbol{\delta}
}
$$

This is the fundamental incremental relationship used by INDI.

Unlike conventional nonlinear dynamic inversion, the complete nonlinear drift term does not need to be explicitly cancelled. Instead, the measured output derivatives at the previous operating point are used as the reference for calculating the required incremental control input.

## 5. INDI Control Law

Neglecting the residual momentarily:

$$
\dot{\boldsymbol{\xi}}
\approx
\dot{\boldsymbol{\xi}}_0
+
\boldsymbol{\beta}(\mathbf{x}_0)\Delta\mathbf{u}
$$

The objective is to achieve the desired output derivatives:

$$
\dot{\boldsymbol{\xi}}=\mathbf{v}
$$

Equating the two expressions:

$$
\mathbf{v}
=
\dot{\boldsymbol{\xi}}_0
+
\boldsymbol{\beta}(\mathbf{x}_0)\Delta\mathbf{u}
$$

Rearranging:

$$
\boxed{
\Delta\mathbf{u}
=
\boldsymbol{\beta}(\mathbf{x}_0)^{-1}
\left(
\mathbf{v}-\dot{\boldsymbol{\xi}}_0
\right)
}
$$

The updated control input is:

$$
\boxed{
\mathbf{u}_{\mathrm{new}}
=
\mathbf{u}_{\mathrm{old}}
+
\boldsymbol{\beta}(\mathbf{x}_0)^{-1}
\left(
\mathbf{v}-\dot{\boldsymbol{\xi}}_0
\right)
}
$$

For the aircraft application:

$$
\Delta\mathbf{u}=
\begin{bmatrix}
\Delta\delta_e\\
\Delta\delta_T
\end{bmatrix}
$$

and the measured output derivatives are:

$$
\dot{\boldsymbol{\xi}}_0=
\begin{bmatrix}
\dot q_0\\
\dot V_0
\end{bmatrix}
$$

Thus, the control increment is calculated using the difference between the desired and measured output derivatives.

## 6. Control Effectiveness Inversion

The control effectiveness matrix must be nonsingular:

$$
\det(\boldsymbol{\beta})\neq 0
$$

For the aircraft model:

$$
\begin{aligned}
\det(\boldsymbol{\beta})
={}&
\frac{q_\infty S T_{\max}}{mI_{yy}}
\\
&\times
\left(
cC_{m\delta_e}\cos\alpha
+
z_T C_{D\delta_e}
\right)
\end{aligned}
$$

Therefore, the inverse is:

$$
\boldsymbol{\beta}^{-1}
=
\frac{1}{\det(\boldsymbol{\beta})}
\begin{bmatrix}
\dfrac{T_{\max}\cos\alpha}{m}
&
-\dfrac{z_T T_{\max}}{I_{yy}}
\\[10pt]
\dfrac{q_\infty S C_{D\delta_e}}{m}
&
\dfrac{q_\infty S c C_{m\delta_e}}{I_{yy}}
\end{bmatrix}
$$

In an actual implementation, the control effectiveness may be estimated rather than known exactly. Denoting the estimated matrix by $\hat{\boldsymbol{\beta}}$, the incremental control law becomes:

$$
\boxed{
\Delta\mathbf{u}
=
\hat{\boldsymbol{\beta}}(\mathbf{x}_0)^{-1}
\left(
\mathbf{v}-\dot{\boldsymbol{\xi}}_0
\right)
}
$$

## 7. Discrete-Time Implementation

At each control iteration, the INDI controller performs the following update:

$$
\Delta\mathbf{u}_k
=
\hat{\boldsymbol{\beta}}_{k-1}^{-1}
\left(
\mathbf{v}_k-\dot{\boldsymbol{\xi}}_{k-1}
\right)
$$

The actuator commands are updated incrementally:

$$
\boxed{
\mathbf{u}_k
=
\mathbf{u}_{k-1}
+
\Delta\mathbf{u}_k
}
$$

For the aircraft:

$$
\begin{bmatrix}
\delta_{e,k}\\
\delta_{T,k}
\end{bmatrix}
=
\begin{bmatrix}
\delta_{e,k-1}\\
\delta_{T,k-1}
\end{bmatrix}
+
\begin{bmatrix}
\Delta\delta_{e,k}\\
\Delta\delta_{T,k}
\end{bmatrix}
$$

The measured pitch acceleration and airspeed acceleration are used to calculate the incremental control command.

---

## 8. Summary of the INDI Control Structure

The complete control sequence is:

1. Obtain the reference pitch rate and airspeed.
2. Calculate the tracking errors.
3. Use the PI controllers to generate the desired output derivatives.
4. Measure the current pitch acceleration and airspeed acceleration.
5. Evaluate the control effectiveness matrix.
6. Calculate the required incremental elevator and throttle commands.
7. Update the previous actuator commands.

The fundamental INDI relationship is:

$$
\boxed{
\Delta\mathbf{u}
=
\hat{\boldsymbol{\beta}}^{-1}
\left(
\mathbf{v}-\dot{\boldsymbol{\xi}}_0
\right)
}
$$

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

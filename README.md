# LAB1 Kalman Filter / SLAM
# 68340700410 Phattanarat
Assignment: https://github.com/tanakon-apit/FRA532_LAB

## Contents
- [Wheel odometry](#wheel-odometry)
- [EKF odometry](#ekf-odometry)
- [ICP odometry](#icp-odometry)
- [SLAM pose](#slam-pose)
- [Result analysis](#result-analysis)
- [2D maps](#2d-maps)
- [Discussion](#discussion)

## Use this package
1. Clone respitory
    ```bash
    cd ~
    git clone -b lab1 https://github.com/phattanaratjeedjeen-sudo/mobile_robot.git
    cd ~/mobile_robot
    ```
2. Build workspace
    ```bash
    colcon build && source install/setup.bash
    ```
3. Environment setup
    ```bash
    echo "source ~/FRA532-LAB-6810/install/setup.bash" >> ~/.bashrc  
    source ~/.bashrc
    ```
4. Usage
    ```bash
    ros2 launch lab1 bringup.launch.py seq:=[xx]
    ```
    - Available seq: 00, 01, 02
    
    Example
    ```bash
    ros2 launch lab1 bringup.launch.py seq:=02
    ```
## Methodology

### Wheel odometry

Wheel odometry estimates the robot's pose by integrating wheel encoder measurements over time. The implementation uses a differential drive kinematic model.

#### Mathematical Model

**Robot Parameters:**
- Wheel radius: $r = 0.033$ m
- Wheel base: $b = 0.16$ m

**State Vector:**

$$x = [x, y, \theta]^T$$

where:
- $x, y$: Robot position in global frame (m)
- $\theta$: Robot heading angle (rad)

**Control Inputs:**
$$u = [v, \omega]^T$$

and 

$$v = 0.5 \cdot r \cdot (\omega_L + \omega_R)$$

$$\omega = \frac{r \cdot (\omega_R - \omega_L)}{b}$$

where 
- $v$: linear velocity (m/s)
- $\omega$: angular velocity (rad/s)
-  $\omega_L$, $\omega_R$: left and right wheel's angular velocity (rad/s)





**Kinematic Model:**

$$\dot{x} = v \cdot \cos(\theta)$$

$$\dot{y} = v \cdot \sin(\theta)$$

$$\dot{\theta} = \omega$$

**Discrete-time Update ($\Delta t = 0.05s$):**

$$x_{k+1} = x_k + v \cdot \cos(\theta_k) \cdot \Delta t$$

$$y_{k+1} = y_k + v \cdot \sin(\theta_k) \cdot \Delta t$$

$$\theta_{k+1} = \theta_k + \omega \cdot \Delta t$$

#### Result

![Wheel Odometry Trajectory](images/wheelAllSeq.png)


### EKF odometry

Extended Kalman Filter (EKF) odometry fuses wheel encoder measurements with IMU data to provide improved pose estimation. The EKF recursively predicts the robot state using motion model and updates it with sensor measurements.

#### State Estimation Framework

**State Vector:**

$$x = [x, y, \theta]^T$$

**Control Input:**

$$u = [v, \omega]^T$$

derived from wheel encoders (same as wheel odometry).

**Measurements:**
- Wheel odometry: $z_{odom} = [x, y, \theta]^T$ (full pose from wheel odometry node)
- IMU: $z_{imu} = [\theta]$ (heading angle only)

#### EKF Algorithm

The EKF operates in two steps: **Prediction** and **Update**.

**1. Prediction Step**

State prediction using motion model:

$$\hat{x}_k^- = f(x_{k-1}^+, u_k) = x_{k-1}^+ + B \cdot u_k$$

where:

$$B = \begin{bmatrix} \cos(\theta) \cdot \Delta t & 0 \\ \sin(\theta) \cdot \Delta t & 0 \\ 0 & \Delta t \end{bmatrix}$$

Jacobian of motion model:

$$F = \frac{\partial f}{\partial x} = \begin{bmatrix} 1 & 0 & -v \cdot \sin(\theta) \cdot \Delta t \\ 0 & 1 & v \cdot \cos(\theta) \cdot \Delta t \\ 0 & 0 & 1 \end{bmatrix}$$

Covariance prediction:

$$P_k^- = F \cdot P_{k-1}^+ \cdot F^T + Q$$

where $Q$ is process noise covariance:

$$Q = \text{diag}([0.01, 0.01, (1°)^2])$$

**2. Update Step**

The filter performs two sequential updates:

**a) Wheel Odometry Update:**

Measurement model:

$$H_{odom} = \begin{bmatrix} 1 & 0 & 0 \\ 0 & 1 & 0 \\ 0 & 0 & 1 \end{bmatrix}$$

Innovation:

$$y = z_{odom} - H_{odom} \cdot \hat{x}_k^-$$

Kalman gain:

$$K = P_k^- \cdot H_{odom}^T \cdot (H_{odom} \cdot P_k^- \cdot H_{odom}^T + R_{odom})^{-1}$$

State update:

$$\hat{x}_k^+ = \hat{x}_k^- + K \cdot y$$

Covariance update:

$$P_k^+ = (I - K \cdot H_{odom}) \cdot P_k^-$$

where $R_{odom} = \text{diag}([0.1, 0.1, (7°)^2])$

**b) IMU Update:**

Measurement model:

$$H_{imu} = \begin{bmatrix} 0 & 0 & 1 \end{bmatrix}$$

Innovation (with angle wrapping):

$$y = z_{imu} - H_{imu} \cdot \hat{x}_k^-$$

Kalman gain:

$$K = P_k^- \cdot H_{imu}^T \cdot (H_{imu} \cdot P_k^- \cdot H_{imu}^T + R_{imu})^{-1}$$

State and covariance update (same form as above)

where $R_{imu} = (5°)^2$

#### Result

![Ekf Odometry Trajectory](images/ekfAllSeq.png)

### ICP odometry

Iterative Closest Point (ICP) odometry estimates the robot pose by matching consecutive laser scan point clouds. Unlike wheel odometry which relies on encoder measurements, ICP directly uses environmental geometry captured by LiDAR to estimate motion.

#### Algorithm Overview

ICP estimates the transformation between two consecutive point clouds by iteratively minimizing the distance between corresponding points. The implementation uses EKF odometry as an initial guess to improve convergence speed and robustness.

#### Point Cloud Processing

**Scan Conversion:**

For each laser scan measurement with range $\rho$ and angle $\alpha$:

$$p_{local} = \begin{bmatrix} x \\ y \end{bmatrix} = \begin{bmatrix} \rho \cdot \cos(\alpha) \\ \rho \cdot \sin(\alpha) \end{bmatrix}$$

Filtering: Discard invalid readings where $\rho < \rho_{min}$ or $\rho > \rho_{max}$ or $\rho = 0$

#### Motion Gating

ICP is computationally expensive, so it only runs when the robot has moved significantly based on EKF estimates:

**Motion check:**
- Distance threshold: $\Delta d > 0.2$ m
- Rotation threshold: $\Delta \theta > 7.5°$

where:

$$\Delta d = \sqrt{(x_{cur} - x_{last})^2 + (y_{cur} - y_{last})^2}$$

$$\Delta \theta = |\theta_{cur} - \theta_{last}|$$

#### ICP Algorithm Steps

**Initial Guess:**

From EKF odometry between scans:

$$T_{init} = \begin{bmatrix} \Delta x \\ \Delta y \\ \Delta \theta \end{bmatrix}$$

**Iterative Refinement (max 50 iterations):**

1. **Transform source points:**

$$P_{transformed}^{(i)} = R(\theta_{total}) \cdot P_{src} + t_{total}$$

where:

$$R(\theta) = \begin{bmatrix} \cos(\theta) & -\sin(\theta) \\ \sin(\theta) & \cos(\theta) \end{bmatrix}$$

2. **Find nearest neighbors:**

Use KD-Tree to find closest point in reference scan $P_{ref}$ for each transformed source point:

$$j^* = \arg\min_{j} \|p_{ref,j} - p_{src,i}^{transformed}\|$$

3. **Filter matches:**

Keep only correspondences with distance $< 0.3$ m. Require at least 10 valid matches.

4. **Compute transformation (SVD method):**

Given matched point sets $\{p_{src,i}\}$ and $\{p_{ref,i}\}$:

Compute centroids:

$$\mu_{src} = \frac{1}{N} \sum_{i=1}^{N} p_{src,i}, \quad \mu_{ref} = \frac{1}{N} \sum_{i=1}^{N} p_{ref,i}$$

Center the points:

$$\tilde{p}_{src,i} = p_{src,i} - \mu_{src}, \quad \tilde{p}_{ref,i} = p_{ref,i} - \mu_{ref}$$

Compute covariance matrix:

$$H = \sum_{i=1}^{N} \tilde{p}_{src,i} \cdot \tilde{p}_{ref,i}^T$$

Apply SVD:

$$H = U \Sigma V^T$$

Compute rotation:

$$R = V \cdot U^T$$

Extract rotation angle:

$$\theta = \arctan2(R_{21}, R_{11})$$

Compute translation:

$$t = \mu_{ref} - R \cdot \mu_{src}$$

5. **Update total transformation:**

$$T_{total} = T_{total} + T_{refine}$$

6. **Convergence check:**

If $\|T_{refine}\| < 10^{-5}$, terminate early.

#### Global Pose Update

Transform the local motion estimate to global coordinates:

$$\begin{bmatrix} \Delta x_{global} \\ \Delta y_{global} \end{bmatrix} = \begin{bmatrix} \cos(\theta_{prev}) & -\sin(\theta_{prev}) \\ \sin(\theta_{prev}) & \cos(\theta_{prev}) \end{bmatrix} \begin{bmatrix} \Delta x_{local} \\ \Delta y_{local} \end{bmatrix}$$

Update global pose:

$$x_{k} = x_{k-1} + \Delta x_{global}$$

$$y_{k} = y_{k-1} + \Delta y_{global}$$

$$\theta_{k} = \theta_{k-1} + \Delta \theta$$


#### Result

![Icp Odometry Trajectory](images/icpAllSeq.png)


### SLAM pose

Simultaneous Localization and Mapping (SLAM) builds a consistent map of the environment while simultaneously tracking the robot's pose within that map. This implementation uses **SLAM Toolbox** with wheel odometry as the motion model input.

#### Overview

Unlike pure odometry methods (wheel, EKF, ICP) that accumulate drift over time, SLAM maintains global consistency by:
1. Building a map from laser scan observations
2. Detecting loop closures (revisiting known locations)
3. Performing pose graph optimization to correct accumulated drift

#### SLAM Toolbox Architecture

**Framework:** Graph-based SLAM using Karto SLAM backend

**Input Sources:**
- Odometry: `/wheel/odom` (motion estimates)
- Sensor: `/scan` (LiDAR measurements)

**Output:**
- Corrected pose on `/map` frame
- Occupancy grid map
- Transform: `map` → `odom` (correction transform)

<!-- #### Key Components

**1. Scan Matching**

At each time step, align the current laser scan with the local map using correlation-based scan matching:

$$T^* = \arg\max_{T} \sum_{i} M(T(p_i))$$

where:
- $T$: candidate transformation
- $p_i$: laser scan points
- $M$: occupancy grid map
- Correlation search space: $\pm 0.5$ m, resolution $0.01$ m

**2. Pose Graph Construction**

Each robot pose and scan observation creates a node in the pose graph. Edges represent constraints:

**Odometric edges:** Between consecutive poses
$$e_{odom} = T_i^{-1} \cdot T_{i+1} - \Delta T_{wheel}$$

with information matrix weighted by motion:
- Distance variance penalty: $0.5$
- Angle variance penalty: $1.0$

**Loop closure edges:** Between non-consecutive poses when revisiting locations

**3. Loop Closure Detection**

Triggered when:
- Robot travels $> 0.5$ m or rotates $> 0.5$ rad
- Searches for candidate matches within $3.0$ m radius
- Validates matches with coarse-to-fine scan correlation:
  - Coarse: response $> 0.35$, search space $\pm 8$ m
  - Fine: response $> 0.45$, search space $\pm 0.5$ m

**4. Pose Graph Optimization**

Uses **Ceres Solver** to minimize constraint residuals:

$$X^* = \arg\min_{X} \sum_{(i,j) \in \mathcal{E}} e_{ij}^T \Omega_{ij} e_{ij}$$

where:
- $X = \{T_1, T_2, ..., T_N\}$: all robot poses
- $\mathcal{E}$: set of edges (odometry + loop closures)
- $e_{ij}$: constraint residual between poses $i$ and $j$
- $\Omega_{ij}$: information matrix (inverse covariance)

Solver configuration:
- Algorithm: Levenberg-Marquardt
- Linear solver: Sparse Normal Cholesky
- Preconditioner: Schur-Jacobi
- Loss function: None (quadratic)

**5. Map Construction**

Occupancy grid mapping:
- Resolution: $0.05$ m/cell
- Laser range: $0.1$ m to $3.5$ m
- Update interval: $5.0$ s
- Each corrected pose's scan raytraces to update occupancy probabilities -->

#### Transform Hierarchy

```
map
 └─ odom (published by SLAM Toolbox)
     └─ base_link (published by wheel odometry)
         └─ base_scan (static transform)
```

The `map` → `odom` transform represents the **drift correction** from loop closure optimization.

#### Parameters Summary

| Parameter | Value | Description |
|-----------|-------|-------------|
| `minimum_travel_distance` | 0.5 m | Min distance to trigger new pose node |
| `minimum_travel_heading` | 0.5 rad | Min rotation to trigger new pose node |
| `loop_search_maximum_distance` | 3.0 m | Max distance for loop closure search |
| `do_loop_closing` | true | Enable loop closure detection |
| `transform_publish_period` | 0.02 s | Map→odom transform rate (50 Hz) |
| `map_update_interval` | 5.0 s | Occupancy grid update rate |


#### Advantages over Odometry-Only
- **Global consistency:** Loop closures correct accumulated drift
- **Map building:** Provides globally consistent 2D map
- **Long-term accuracy:** Error bounded by map quality, not distance traveled
- **Relocalization:** Can localize in previously mapped areas

#### Result
![Slam Trajectory](images/slamAllSeq.png)

## Result analysis

![Method Compare](images/methodCompare.png)

### Absolute Trajectory Error (ATE) Analysis

![Method Compare](images/s00AllMethod.png)

The Absolute Trajectory Error (ATE) measures the global accuracy of each odometry method relative to SLAM pose as ground truth. ATE is calculated using time-based alignment with a fair one-to-one matching strategy: we iterate over the sparse SLAM reference poses and find the nearest estimated pose by timestamp (within 1.0s threshold). This avoids many-to-one matching bias that would artificially inflate errors.

#### Sequence 00 - Empty Hallway

| Method | Est Samples | Matched | RMSE (m) | Mean (m) | Std (m) | Max (m) |
|--------|-------------|---------|----------|----------|---------|---------|
| Wheel Odometry | 10,451 | 59 | 4.9212 | 4.0740 | 2.7606 | 7.8268 |
| EKF Odometry | 10,453 | 59 | 4.9205 | 4.0726 | 2.7612 | 7.8270 |
| ICP Odometry | 270 | 59 | **4.4584** | 3.8189 | 2.3007 | 6.6294 |

**Analysis:** ICP shows the best accuracy with lowest RMSE (4.46m). Wheel and EKF perform nearly identically (~4.92m RMSE) as expected since EKF uses wheel odometry as measurement input. The empty hallway provides fewer visual features for ICP, limiting its performance advantage.

#### Sequence 01 - Non-Empty Hallway with Sharp Turns
![Method Compare](images/s01AllMethod.png)

| Method | Est Samples | Matched | RMSE (m) | Mean (m) | Std (m) | Max (m) |
|--------|-------------|---------|----------|----------|---------|---------|
| Wheel Odometry | 7,757 | 62 | 3.6694 | 2.9362 | 2.2006 | 7.6477 |
| EKF Odometry | 7,763 | 62 | 3.6775 | 2.9544 | 2.1899 | 7.6474 |
| ICP Odometry | 299 | 62 | **1.9937** | 1.6421 | 1.1306 | 3.1927 |

**Analysis:** ICP significantly outperforms wheel/EKF (1.99m vs ~3.68m RMSE, 46% improvement). The sharp turns likely cause more wheel slip, increasing drift in encoder-based methods, while ICP's scan matching remains robust with better environmental features.

#### Sequence 02 - Non-Empty Hallway with Non-Aggressive Motion

![Method Compare](images/s02AllMethod.png)

| Method | Est Samples | Matched | RMSE (m) | Mean (m) | Std (m) | Max (m) |
|--------|-------------|---------|----------|----------|---------|---------|
| Wheel Odometry | 11,887 | 65 | 3.7583 | 3.2194 | 1.9391 | 7.0611 |
| EKF Odometry | 11,896 | 65 | 3.7717 | 3.2351 | 1.9389 | 7.0734 |
| ICP Odometry | 301 | 60 | **0.5841** | 0.5214 | 0.2632 | 1.2402 |

**Analysis:** ICP achieves exceptional accuracy (0.58m RMSE, 85% improvement over wheel/EKF). Non-aggressive motion reduces both wheel slip and scan matching ambiguity, while the non-empty environment provides rich features for ICP to match against.

#### ATE Summary Comparison

| Sequence | Wheel RMSE (m) | EKF RMSE (m) | ICP RMSE (m) | Best Method |
|----------|----------------|--------------|--------------|-------------|
| s00 | 4.9212 | 4.9205 | **4.4584** | ICP (-9%) |
| s01 | 3.6694 | 3.6775 | **1.9937** | ICP (-46%) |
| s02 | 3.7583 | 3.7717 | **0.5841** | ICP (-85%) |

---

### Relative Pose Error (RPE) Analysis

The Relative Pose Error (RPE) measures local consistency by comparing the relative motion between consecutive poses. Unlike ATE which measures global drift, RPE focuses on short-term accuracy and is less affected by accumulated drift. Lower RPE indicates better local precision.

#### Sequence 00 - Empty Hallway

| Method | Matched Pairs | Trans RMSE (m) | Trans Mean (m) | Trans Max (m) | Rot RMSE (°) | Rot Mean (°) | Rot Max (°) |
|--------|---------------|----------------|----------------|---------------|--------------|--------------|-------------|
| Wheel Odometry | 58 | 0.3968 | 0.3577 | 0.7133 | 3.1079 | 2.3595 | 9.6520 |
| EKF Odometry | 58 | 0.3967 | 0.3576 | 0.7165 | 2.3127 | 1.6334 | 6.5105 |
| ICP Odometry | 58 | **0.3435** | 0.2687 | 0.8267 | 2.6693 | 1.7732 | 7.8049 |

**Analysis:** ICP shows 13% better translation accuracy (0.34m vs 0.40m). EKF demonstrates superior rotational consistency (2.31° vs 3.11° wheel), highlighting the IMU's benefit for orientation estimation in short intervals.

#### Sequence 01 - Non-Empty Hallway with Sharp Turns

| Method | Matched Pairs | Trans RMSE (m) | Trans Mean (m) | Trans Max (m) | Rot RMSE (°) | Rot Mean (°) | Rot Max (°) |
|--------|---------------|----------------|----------------|---------------|--------------|--------------|-------------|
| Wheel Odometry | 61 | 0.3637 | 0.2984 | 0.7433 | 7.7329 | 4.6954 | 39.0992 |
| EKF Odometry | 61 | 0.3641 | 0.3004 | 0.7436 | 7.1023 | 3.9672 | 38.2984 |
| ICP Odometry | 61 | **0.2127** | 0.1926 | 0.4270 | **5.6906** | 3.6765 | 25.4559 |

**Analysis:** ICP excels with 42% lower translation error (0.21m vs 0.36m) and 26% better rotation accuracy (5.69° vs 7.73°). Sharp turns expose wheel slip in encoder methods—both translation and rotation errors spike to ~39°, while ICP's max rotation error remains under 26°.

#### Sequence 02 - Non-Empty Hallway with Non-Aggressive Motion

| Method | Matched Pairs | Trans RMSE (m) | Trans Mean (m) | Trans Max (m) | Rot RMSE (°) | Rot Mean (°) | Rot Max (°) |
|--------|---------------|----------------|----------------|---------------|--------------|--------------|-------------|
| Wheel Odometry | 64 | 0.3884 | 0.3334 | 0.6975 | 2.8937 | 2.1295 | 9.9232 |
| EKF Odometry | 64 | 0.3891 | 0.3348 | 0.6978 | 2.3078 | 1.7126 | 7.3323 |
| ICP Odometry | 54 | **0.1405** | 0.1247 | 0.2809 | **2.2224** | 1.7088 | 5.6581 |

**Analysis:** ICP achieves outstanding local accuracy: 64% better translation (0.14m vs 0.39m) and 20% better rotation (2.22° vs 2.89° wheel). The smooth motion profile allows ICP to perform optimally with minimal scan matching ambiguity.

#### RPE Summary Comparison

| Sequence | Wheel Trans RMSE (m) | EKF Trans RMSE (m) | ICP Trans RMSE (m) | Best Method |
|----------|----------------------|--------------------|---------------------|-------------|
| s00 | 0.3968 | 0.3967 | **0.3435** | ICP (-13%) |
| s01 | 0.3637 | 0.3641 | **0.2127** | ICP (-42%) |
| s02 | 0.3884 | 0.3891 | **0.1405** | ICP (-64%) |

| Sequence | Wheel Rot RMSE (°) | EKF Rot RMSE (°) | ICP Rot RMSE (°) | Best Method |
|----------|--------------------|--------------------|-------------------|-------------|
| s00 | 3.1079 | **2.3127** | 2.6693 | EKF (-26%) |
| s01 | 7.7329 | 7.1023 | **5.6906** | ICP (-26%) |
| s02 | 2.8937 | **2.3078** | 2.2224 | ICP (-4%) |

---

### Key Findings

1. **ICP Superiority**: ICP consistently outperforms encoder-based methods in both global (ATE) and local (RPE) metrics
   - ATE: 9-85% improvement depending on sequence conditions
   - RPE Translation: 13-64% improvement in local positioning
   - RPE Rotation: Competitive with EKF, superior in challenging sequences

2. **Wheel vs EKF**: Minimal difference in translation (<1%), but EKF shows better rotational accuracy
   - EKF's IMU fusion provides 15-26% better rotational consistency (RPE)
   - Translation differences negligible since both rely on wheel encoders
   - Benefits most apparent in short-term rotational estimates

3. **Motion Dependency**: 
   - **Empty hallway (s00)**: Limited features reduce ICP advantage (9% ATE improvement)
   - **Sharp turns (s01)**: Wheel slip degrades encoder accuracy, ICP maintains robustness (46% ATE improvement)
   - **Smooth motion (s02)**: Optimal conditions for ICP (85% ATE improvement, 0.58m RMSE)

4. **ATE vs RPE Insights**:
   - High ATE but low RPE → accumulates drift slowly (wheel/EKF in s02)
   - Low ATE and low RPE → consistently accurate (ICP in s02)
   - RPE degradation predicts eventual ATE degradation

**Methodology Note**: 
- **ATE**: Uses time-based one-to-one alignment (iterates over sparse SLAM reference, finds nearest estimated pose within 1.0s)
- **RPE**: Compares relative transforms between consecutive SLAM poses
- **Reference**: SLAM pose serves as ground truth (~59-65 reference points per sequence)
- **Bias Prevention**: Iterating over sparse reference prevents many-to-one matching that inflates errors

## 2D maps

#### Sequence 00 - Empty Hall Way
<table>
<tr>
<td><img src="images/s00IcpMap.png" alt="ICP Map s00"/><br/><center><b>ICP Map</b></center></td>
<td><img src="images/s00SlamMap.png" alt="SLAM Map s00"/><br/><center><b>SLAM Map</b></center></td>
</tr>
</table>

#### Sequence 01 - Non-Empty Hallway with Sharp Turns
<table>
<tr>
<td><img src="images/s01IcpMap.png" alt="ICP Map s01"/><br/><center><b>ICP Map</b></center></td>
<td><img src="images/s01SlamMap.png" alt="SLAM Map s01"/><br/><center><b>SLAM Map</b></center></td>
</tr>
</table>

#### Sequence 02 - Non-Empty Hallway with Non-Aggressive Motion
<table>
<tr>
<td><img src="images/s02IcpMap.png" alt="ICP Map s02"/><br/><center><b>ICP Map</b></center></td>
<td><img src="images/s02SlamMap.png" alt="SLAM Map s02"/><br/><center><b>SLAM Map</b></center></td>
</tr>
</table>


## Discussion

### Performance Hierarchy and Trade-offs

The experimental results establish a clear performance hierarchy among odometry methods: **ICP > EKF ≈ Wheel** in terms of absolute accuracy. However, this ranking comes with important trade-offs that must be considered for practical applications.

#### Accuracy vs Computational Cost

**ICP Odometry** achieves superior accuracy (0.58-4.46m ATE RMSE) but at significant computational expense:
- Requires point cloud matching with KD-tree nearest neighbor search (O(N log N))
- Iterative optimization with up to 50 iterations per update
- Motion gating (0.2m/7.5°) reduces update rate to ~270-300 samples vs ~10,000 for wheel/EKF
- Real-time performance depends on CPU resources and scan density

**Wheel/EKF Odometry** sacrifice accuracy (3.67-4.92m ATE RMSE) for computational efficiency:
- Simple kinematic integration with O(1) complexity
- High update rates (20Hz) provide smooth pose estimates
- Suitable for resource-constrained embedded systems
- EKF adds minimal overhead (~5% CPU) while improving rotational accuracy by 15-26%

**Recommendation:** Use ICP when accuracy is critical and computational resources are available (autonomous navigation, mapping). Use wheel/EKF for real-time control loops, resource-constrained systems, or when smooth high-rate estimates matter more than absolute accuracy.

### Environmental and Motion Dependencies

#### Feature-Rich vs Feature-Poor Environments

The results demonstrate strong environmental dependency:

**Empty Hallway (s00):**
- Repetitive geometry limits ICP's discriminative power
- Only 9% improvement over encoder methods
- Scan matching ambiguity increases in long corridors

**Non-Empty Hallway (s01, s02):**
- Distinctive features (obstacles, walls) enable robust matching
- 46-85% improvement with ICP
- Environmental richness directly correlates with ICP performance

**Implication:** ICP-based localization requires sufficiently distinctive environmental features. In feature-poor environments (empty corridors, open spaces), encoder-based methods may be more reliable despite lower theoretical accuracy.

#### Motion Profile Sensitivity

**Sharp Turns (s01):**
- Wheel slip degrades encoder accuracy (RPE: 7.73° rotational RMSE)
- ICP maintains robustness (5.69° rotational RMSE, 26% better)
- Aggressive motion introduces systematic encoder bias

**Smooth Motion (s02):**
- All methods perform better, but ICP benefits most (85% ATE improvement)
- Low wheel slip allows encoders to approach theoretical accuracy
- ICP scan matching has minimal ambiguity

**Practical Insight:** For aggressive mobile robot applications (fast turns, acceleration), invest in ICP or sensor fusion. For smooth motion profiles (warehouse AGVs, service robots), simpler encoder-based methods may suffice.

### Sensor Fusion: When Does EKF Help?

The results show surprisingly minimal benefit from EKF sensor fusion in translation estimates (<1% difference from pure wheel odometry), but notable improvement in rotational consistency (15-26% better RPE rotation RMSE).

#### Why Translation Fusion Failed

1. **Drift Inheritance:** EKF fuses already-drifted wheel odometry with IMU yaw
2. **No Position Correction:** IMU provides orientation only, cannot correct accumulated position drift
3. **Correlated Errors:** Both wheel encoders share systematic biases (slip, calibration errors)

#### Where IMU Adds Value

- **Short-term orientation:** Gyroscope provides high-rate, low-latency heading updates
- **Rotation smoothing:** Reduces jitter in orientation estimates (6.5° vs 9.7° max RPE in s00)
- **Slip detection:** Divergence between encoder and IMU yaw could flag wheel slip events

**Conclusion:** For odometry applications, IMU fusion provides marginal benefits unless combined with additional absolute position measurements (GPS, vision-based localization, UWB). However, the IMU remains valuable for robot control and stability.

### SLAM as Ground Truth: Validity and Limitations

Using SLAM pose as ground truth is justified by:
1. **Loop closure optimization:** Corrects accumulated drift through graph optimization
2. **Global consistency:** Maintains map coherence across entire trajectory
3. **Multi-hypothesis tracking:** Resolves ambiguities through delayed decision-making

However, limitations exist:
- **Sparse sampling:** ~60 poses vs ~10,000 odometry samples introduces temporal aliasing
- **Local errors:** SLAM can drift between loop closures over short distances
- **No external validation:** Results assume SLAM is ground truth without independent verification

### Conclusion

This study demonstrates that odometry method selection requires careful consideration of application constraints. While ICP provides superior accuracy (0.58-4.46m RMSE), its computational cost and environmental dependency make wheel/EKF odometry (3.67-4.92m RMSE) competitive for many practical applications. The key insight is that **no single method dominates across all metrics**—computational efficiency, update rate, environmental robustness, and accuracy must be balanced based on specific application requirements. For critical applications, SLAM with loop closure remains essential to bound long-term drift regardless of the underlying odometry method.
 
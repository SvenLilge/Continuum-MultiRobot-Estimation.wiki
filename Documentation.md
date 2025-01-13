This repository provides two C++ classes to enable continuum robot state estimation. The first is responsible for the estimation itself, while the second provides a 3D rendering of the result. Example usage of the code can be found [alongside the open-source code](https://github.com/SvenLilge/Continuum-MultiRobot-Estimation/tree/main/src/examples).

# Continuum Robot State Estimator

The following provides an overview of the `ContinuumRobotStateEstimator` class in C++ for managing and estimating the state of coupled continuum robots. The class structures information into multiple nested structures and supports state estimation using different sensor measurements, while handling coupling constraints. Three sensor measurement types are supported: (1) absolute pose measurements, (2) absolute strain measurements (elongation, shear, twisting, bending), and (3) measurements from a 4 core FBG sensor as outlined in the paper.

### Nested Structures

#### RobotTopology

Defines the topology of the robot system.

```cpp
struct RobotTopology
```

- **Coupling**: Defines the coupling constraints present in the continuum robot topology.

  ```cpp
  struct Coupling
  ```

  - `unsigned int idxA`: Index of the first robot (A) involved in the coupling. Robots are indexed from `0` to `N-1`, where `N` is the total number of robots.
  - `unsigned int idxB`: Index of the second robot (B) involved in the coupling. Robots are indexed from `0` to `N-1`, where `N` is the total number of robots. Setting `idxB` to `N` couples robot A to a common end-effector instead (e.g., an end-effector platform of a parallel continuum robot).
  - `unsigned int coupling_node_robot_A`: Index of robot A's node involved in the coupling (starting at `0`).
  - `unsigned int coupling_node_robot_B`: Index of robot B's node involved in the coupling (starting at `0`).
  - `Eigen::Matrix4d T_bA_c`: Transformation from robot A body frame to coupling frame.
  - `Eigen::Matrix4d T_bB_c`: Transformation from robot B body frame to coupling frame.
  - `Eigen::Matrix<int,6,1> mask`: Constraint mask for coupling. The first three indices correspond to the x, y and z position, while the letter three correspond to the orientation. Setting the mask to `0` ignores the corresponding degree of freedom during coupling, allowing to implement a variety of joints (e.g., for a rigid connection we have `1,1,1,1,1,1` and for a spherical joint we have `1,1,1,0,0,0`). The mask is applied in the coupling frame.



- **Other Members**:

  - `unsigned int N`: Number of robots in topology.
  - `std::vector<unsigned int> K`: Number of discrete estimation per robot.
  - `std::vector<unsigned int> M`: Number of interpolation nodes per robot (`M=1` corresponds to no interpolation, `M=2` adds one additional node between discrete notes, etc).
  - `std::vector<double> L`: Total arclength of each robot.
  - `std::vector<Eigen::Matrix4d> Ti0`: Vector of base frames for each robot, expressed in the global world frame.
  - `bool common_end_effector`: Indicates if there is a common end-effector that the robots can be coupled to (e.g., an end-effector platform for parallel continuum robots).
  - `std::vector<bool> lock_first_pose`: Allows locking the first pose of each robot to the initial guess during optimization.
  - `std::vector<bool> lock_last_pose`: Allows locking the last pose of each robot to the initial guess during optimization.
  - `std::vector<bool> lock_first_strain`: Allows locking the first strain variables of each robot to the initial guess during optimization.
  - `std::vector<bool> lock_last_strain`: Allows locking the last strain variables of each robot to the initial guess during optimization.
  - `std::vector<Coupling> robot_coupling`: Stores all coupling constraints of the topology) using the structure defined above).
  - `std::vector<double> fbg_theta_offset`: If a robot is equipped with an FBG sensor as described in the paper, this parameters describes the rotational offset.
  - `std::vector<double> fbg_core_distance`: If a robot is equipped with an FBG sensor as described in the paper, this parameters describes the distance of the outer cores to the center core.



- **Definition of Frames, Transformation and Indices**

  ![](https://github.com/SvenLilge/Continuum-MultiRobot-Estimation/blob/main/coupling_frames.svg)

#### Hyperparameters

Defines covariance matrices used in state estimation. Currently, the covariances are defined once and are the same for all corresponding terms (e.g., all pose measurements currently use the same covariance matrix).

```cpp
struct Hyperparameters
```

- `Eigen::Matrix<double,6,6> R_pose`: Covariance matrix for absolute pose measurements
- `Eigen::Matrix<double,6,6> R_strain`: Covariance matrix for absolute strain measurements
- `Eigen::Matrix<double,4,4> R_fbg_strain`: Covariance matrix for FBG measurements
- `Eigen::Matrix<double,6,6> R_coupling`: Covariance matrix (i.e., weighting) for the coupling constraints
- `Eigen::Matrix<double,6,6> Qc`: Process noise covariance matrix of GP prior.

#### SystemState

Stores the state of the system. I consists of several `RobotState` structures, one for each continuum robot, which itself consists of several `Node` structures. It can also include an `EndEffectorState`.

```cpp
struct SystemState
```

- **RobotState**:
  ```cpp
  struct RobotState
  ```
  - **Node**:
    ```cpp
    struct Node
    ```
    - `double arclength`: Arclength position of the node.
    - `Eigen::Matrix4d pose, Eigen::Matrix<double,6,1> strain`: Mean of the pose and strain variables at the corresponding arclength. All frames are expressed w.r.t. the global world frame.
    - `Eigen::Matrix<double,6,1> pose_std, Eigen::Matrix<double,6,1> strain_std`: Standard deviation of the pose and strain variables at the corresponding arclength.
    - `Eigen::Matrix3d position_covariance, Eigen::Matrix3d orientation_covariance, Eigen::Matrix3d nu_covariance, Eigen::Matrix3d omega_covariance`: Covariances matrices of the position, orientation, translational and rotational strain variables at the corresponding arclength.
  - `std::vector<Node> estimation_nodes, std::vector<Node> interpolation_nodes, std::vector<Node> queried_nodes`: Node collections for estimation (every `K`th node), interpolation (every `K`th node with additional interpolation as specified using `M`), and queries (additionally queried nodes, see below).
- **EndEffectorState**: Stores pose mean, standard deviation and covariance data for the end effector similarly to the `Node` structure.

#### Options

Defines parameters for the estimation process.

```cpp
struct Options
```

- `enum InitialGuessType {Straight, Last, Custom}, InitialGuessType init_guess_type`: Type of the initial guess to use. Options consider (1) straight continuum robots, (2) the last known state of the system (if solving multiple problems consecutively) and (3) a custom initial guess.
- `SystemState custom_guess`: Custom guess for option chosen above, defined using the `SystemState` structure.
- `Solver {Newton, NewtonLineSearch}, Solver solver`: Type of the solver to use. Options include (1) vanilla Gauss-Newton and (2) Gauss-Newton with Line Search.
- `unsigned int max_optimization_iterations`: Maximum number of iterations during optimization.
- `double convergence_threshold`: Convergence threshold for optimization.
- `bool kirchhoff_rods`: Option to lock the translational strain variables at discrete nodes to `1,0,0` during optimization (i.e., forcing no elongation and shearing deformations - Kirchhoff rod assumption).

#### SensorMeasurement

Represents a single sensor reading.

```cpp
struct SensorMeasurement
```

- `enum Type {Pose, Strain, FBGStrain}, Type type`: Measurement type: (1) absolute pose, (2) absolute strain, (3) FBG measurement.
- `Eigen::MatrixXd value`: Data matrix (pose or strain).
- `Eigen::Matrix<int,6,1> mask`: Option to mask out certain components of the measurement. E.g., setting the mask to `1,1,1,0,0,0` for pose measurements considers only the position of that measurement.
- `unsigned int idx_robot, idx_node`: Indices for the robot and its discrete node to which the measurement corresponds. If `idx_robot` is set to `N` the measurement corresponds to the end-effector pose instead. Measurements at interpolated arclength positions is currently not implemented.

## Constructor

Basic constructor setting the robot topology, hyperparameters and optimization options for the state estimator.

```cpp
ContinuumRobotStateEstimator(RobotTopology topology, Hyperparameters parameters, Options options);
```
## Public Methods

### Setting and Getting

Set and retrieve the robot topology.

```cpp
void setRobotTopology(RobotTopology topology);
RobotTopology getRobotTopology();
```

Set and retrieve the hyperparameters.

```cpp
void setHyperparameters(Hyperparameters parameters);
Hyperparameters getHyperparameters();
```

Set and retrieve the options.

```cpp
void setOptions(Options options);
Options getOptions();
```

### State Estimation

Compute and return a state estimate using a collection of sensor measurements, handed to the function as a vector `std::vector<SensorMeasurement> measurements`. The function returns the system state as well as the optimization cost for each iterations via the variables handed by reference `SystemState &state, std::vector<double> &cost`. Outputs additional details if `verbose_mode` is set to true, which can be helpful for debugging.

```cpp
bool computeStateEstimate(SystemState &state, std::vector<double> &cost, std::vector<SensorMeasurement> measurements, bool verbose_mode = false);
```

Retrieve the current system state. Should be called after computing a state estimate.


```cpp
SystemState getSystemState();
```

Query additional states at arclengths specified in `std::vector<std::pair<unsigned int,double>> arclengths`. The passed vector holds pairs of robot indices and arclengths, indicating that the state estimate of a the corresponding robot at the corresponding arclength is requested. The states are incorporated into the passed `SystemState &state` and can be accessed via `std::vector<Node> queried_nodes`.


```cpp
void queryAdditionalStates(SystemState &state, std::vector<std::pair<unsigned int,double>> arclengths);
```



### Printing

Prints the mean of a provided system state in the terminal.

```cpp
void printStateMean(SystemState state);
```

Prints detailed information about a given robot node in the terminal.

```cpp
void printNodeInfo(SystemState::RobotState::Node node);
```

# Visualizer

The following provides an over of the `Visualizer` class in C++ for rendering the state estimate of continuum robots.

## Constructors

Creates a visualizer with a given robot topology.

```cpp
Visualizer(ContinuumRobotStateEstimator::RobotTopology topology);
~Visualizer();
```

## Public Methods

### Update Visualization

Updates the visualization with a new system state.
- `state`: The current state to render.
- `render_frames`: Whether to render coordinate frames at discrete estimation nodes.
- `render_covariance`: Whether to render position covariance ellipsoids alongside the state mean.
- `n_std`: The number of standard deviations for covariance rendering.

```cpp
void update(ContinuumRobotStateEstimator::SystemState state, bool render_frames = true, bool render_covariance = false, int n_std = 3);
```
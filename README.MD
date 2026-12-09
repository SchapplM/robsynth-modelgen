# Maple toolbox for dynamics of robots

This toolbox contains Maple worksheets for generating dynamics functions for robots.
Starting from a kinematic description, dynamics functions for Matlab/Simulink are generated largely automatically.

The supported types of systems are:
* Serial robots
* Hybrid robots (serial with parallel substructure)
* Robots with moving base
* Parallel robots (symmetric, with fixed base)

This manual gives an overview of how the toolbox is used and how it works. Detailed information should always be taken from the implementation.

The theoretical background of the individual steps can be found in the [given literature](#quellen) and in particular in the comments in the Maple worksheets and the Matlab test scripts. A summary is given in the contribution to the Maple Conference 2020 [SchapplerJobOrt2021](#SchapplerJobOrt2021).

Moritz Schappler, schappler@irt.uni-hannover.de, 2016-03  
(C) Institute of Automatic Control, University of Hannover  
Moritz Schappler, moritz.schappler@imes.uni-hannover.de, 2018-03  
(C) Institute of Mechatronic Systems, University of Hannover

## Contents

* [Starting the code generation](#codeerstellung)
  * [Preparation](#start_vorbereitung)
  * [Alternative 1](#start_alt1)
  * [Alternative 2](#start_alt2)
  * [Kinematic constraints](#start_zwangsbed_expl)
  * [Including additional files](#start_zusatzdateien)
* [Naming scheme of the files](#benennung)
* [Folder structure](#ordnerstruktur)


## Short version of this manual

The following steps have to be performed:

* [Installation and setup of the dependencies](#voraussetzungen)
* [Input of the robot kinematics in the form of the MDH parameters](#start_vorbereitung)
* [Starting the code generation](#start_alt1)
* [Copying the generated files to an own folder structure](#ergebnisordner)

## Prerequisites <a name="voraussetzungen"></a> 

* Operating system: Linux or Windows with the [Windows Subsystem for Linux](https://docs.microsoft.com/en-us/windows/wsl/install-win10) (for the .sh scripts in [Alternative 1](#start_alt1)). Running the Maple worksheets in [Alternative 2](#start_alt2) is also possible on Windows without the Linux subsystem.
* Maple has to be installed
* The following toolboxes have to be downloaded and initialized in the Matlab path in this order (by calling the corresponding `..._path_init.m` in the respective repositories):
  * matlab_toolbox: [GitHub](https://github.com/SchapplM/matlab_toolbox), [LUH internal](https://gitlab.projekt.uni-hannover.de/imes-material/matlab-toolbox), general Matlab functions
  * robotics-dep-ext: [GitHub](https://github.com/SchapplM/robotics-dep-ext), [LUH internal](https://gitlab.projekt.uni-hannover.de/imes-material/matlab-ext), collection of external Matlab functions
  * robotics-toolbox: [GitHub](https://github.com/SchapplM/robotics-toolbox), [LUH internal](https://gitlab.projekt.uni-hannover.de/imes-gruppe-robotik/matlab-robotik-toolbox), robotics toolbox for Matlab
* For the path initialization to work also when Matlab is called from the terminal, the startup.m should be set correctly.
* The Matlab setting "Initial working folder" has to be set to the path of the startup.m that initializes the dependencies (Matlab -> Home -> Preferences -> Matlab -> General). Otherwise, the test scripts do not start during the code generation.
* The path of the robotics repository has to be set for Maple with the file robotics_repo_path (analogous to the template robotics_repo_path.template). If the Linux subsystem is used on Windows, the file robotics_repo_path_linux has to be created as well (see template file)

## Starting the code generation <a name="codeerstellung"></a> 

This section describes the complete procedure for generating Matlab dynamics functions.

### Preparation <a name="start_vorbereitung"></a> 

The MDH parameters of the robot (modified Denavit-Hartenberg parameters according to [KhalilKle1986](#quellen)) have to be entered in the environment variable file robot_env in the directory robot_codegen_definitions.
```
robot_codegen_definitions/robot_env
```
This is a Maple input file and defines Maple variables that are used in all Maple worksheets. The files in the directory robot_codegen_definitions/examples can serve as templates.

The variables "robot_name" (prefix of all file and function names) and "NJ" (number of joints) have to be adapted to the robot.

The variable names in robot_env and in [KhalilKle1986](#quellen)/[BriotKha2015](#quellen) are related as follows. The order of the transformations corresponds to the order of the table rows.

| [KhalilKle1986](#quellen) | Occurrence | robot_env | Description  | Remark |
|---|---|---|---|---|
| a | 3rd bullet below Fig. 6 | v | Predecessor index | Trivial for serial structures (numbers from 0 to NJ-1) |
| gamma | (9) | beta | 1st rotation about z | Only needed for tree structures. Set to zero for serial structures. |
| epsilon | (9) | b | 2nd translation along z | Only needed for tree structures. Set to zero for serial structures. |
| alpha | (7)  | alpha | 3rd rotation about x |   |
| d | (7) | a | 4th translation along x |   |
| theta | (7) | theta | 5th rotation about z | The constant offset to the joint angle, which is time-dependent for revolute joints, is chosen such that the overall transformation fits |
| r | (7) | d | 6th translation along z |   |
| sigma | Text below Fig. 5 | sigma | Type of joint: 0=revolute (1 DoF), 1=prismatic (1 DoF), 2=constant transformation | For joints with sigma=1, qJ_t has to be entered in the parameter d (displacement along z); for sigma=0, qJ_t has to be in theta (rotation about the z-axis) |
| mu | in [BriotKha2015](#quellen) | mu | Actuation (0=passive,1=active) | Only important for implicit constraints |

A list of all variables is given in the section [Definitions](#ordner_definitionen)

After this file has been created, the dynamics functions are generated with Maple as described in the following.

### Alternative 1: Automatic generation of all files (recommended) <a name="start_alt1"></a> 

#### On Linux (e.g. Ubuntu)

The start script is called in the console.
The path to the Maple program file is given in one of two ways:
* the file `MAPLE_BIN.env` in the root folder of this repository (only contains the file path)
* the environment variable `MAPLE_BIN` via `export MAPLE_BIN=/opt/maple2024/bin/maple`.

#### On Windows (Windows Subsystem for Linux)

The start is done with the Linux console of the "Windows Subsystem for Linux" (WSL). The path to the Windows installation of Maple is given, but in the path syntax of the WSL. Maple does not have to be installed in the Linux subsystem.

```bash
export MAPLE_BIN="/mnt/c/Program Files/Maple 2024/bin.X86_64_WINDOWS/cmaple.exe"
```

In addition, the file `MAPLE_BIN.env` should be created, which only contains this path.  
So that the automatic tests can also be started in the WSL, the file `MATLAB_BIN.env` has to be created in the root directory of the repository. It contains the file path to the Matlab program file in WSL syntax, e.g. `/mnt/c/Program Files/MATLAB/R2023b/bin/matlab.exe`.

Alternatively, the "Git Bash" can be used, which is installed automatically when Git is installed on Windows. The paths are then slightly different (`/c/...` instead of `/mnt/c/...`). As of 2024, this is no longer recommended due to poorer integration in Matlab.

#### Procedure

The following call generates all Maple expressions and exports Matlab functions (as described under Alternative 2).
```bash
./robot_codegen_start.sh
```
The following arguments are possible:

* Parallel computation of the Maple worksheets (faster):
  ```
  -p, --parallel
  ```
* Minimal number of generated Matlab functions (only g(q), c(q,qD), M(q)):
  ```
  --minimal
  ```
* Do not run the Matlab test scripts. Useful if the code generation is run from another script (possibly over many robot structures):
  ```
  --notest
  ```
* Only compute the fixed-base functions (shorter computation, useful if the floating-base model is not relevant)
  ```
  --fixb_only
  ```
* Only compute the floating-base functions (useful if the fixed-base model already exists)
  ```
  --floatb_only
  ```
* Perform the computations for a parallel robot (also computes the dynamics of the corresponding serial robot)
  ```
  --parrob
  ```
* Perform the computations for serial-hybrid robots whose kinematic constraints are given in implicit form (also computes the dynamics of the corresponding serial robot)
  ```
  --ic
  ```
* Do not perform the computations for the serial leg chain of the parallel robot or for the open chain of the robot with closed kinematic loops.
  ```
  --not_gen_serial
  ```
* Only compute the kinematics functions
  ```
  --kinematics_only
  ```

For the location of the results see [results folder](#ergebnisordner).

### Alternative 2: Manual generation of all files <a name="start_alt2"></a> 

The following shows the individual commands that are run in the overall script of Alternative 1.

#### Creating symbolic expressions

To initialize the variable definitions, the definitions for the model "twist" or the model "eulxyz" have to be started, depending on how the base kinematics is computed


Twist: the base velocity is included as a time derivative in the generalized coordinates. The orientation is not considered.
Valid if the reaction of the dynamics on the base is not considered.  
Permissible: exoskeletons, prostheses, fixed-mounted robots  
Not permissible: humanoid robots  
```
/robot_codegen_definitions/robot_tree_floatb_twist_definitions.mw
```
The base orientation is described with Euler angles in the XYZ convention (successive rotations about the co-rotated x, y and z axes). For systems with moving base, the following definitions therefore have to be loaded _instead_:
```
/robot_codegen_definitions/robot_tree_floatb_twist_definitions.mw
/robot_codegen_definitions/robot_tree_floatb_eulxyz_definitions.mw
```
To create expressions for the dynamics in explicit form (not: regressor form), the Maple worksheets have to be started in the following order:
```
/robot_codegen_definitions/robot_tree_kinematic_parameter_list.mw

(/robot_codegen_constraints/%RN%_kinematic_constraints.mw)

/robot_codegen_kinematics/robot_tree_floatb_rotmat_mdh_kinematics.mw
/robot_codegen_kinematics/robot_tree_floatb_rotmat_kinematics_com_worldframe_par1.mw
/robot_codegen_kinematics/robot_tree_floatb_rotmat_velocity_worldframe_par1.mw
/robot_codegen_kinematics/robot_tree_floatb_rotmat_velocity_linkframe.mw

/robot_codegen_energy/robot_tree_floatb_rotmat_energy_worldframe_par1.mw
/robot_codegen_energy/robot_tree_floatb_rotmat_energy_worldframe_par2.mw
/robot_codegen_energy/robot_tree_floatb_rotmat_energy_linkframe_par2.mw

/robot_codegen_dynamics/robot_tree_floatb_rotmat_lagrange_worldframe_par12.mw
/robot_codegen_dynamics/robot_tree_floatb_rotmat_dynamics_worldframe_par12.mw
```
To create the dynamics with parameter set par2, the corresponding variable has to be changed in the header of robot_tree_floatb_rotmat_dynamics_worldframe_par12.mw. Otherwise, no input is necessary. 

If the Matlab export takes too long, the degree of optimization of the code export can be reduced by setting the variable codegen_opt to 1 instead of 2 (useful from 20 joints on).

For the dynamics in regressor form, the following Maple worksheets have to be run in addition.
This currently only works for serial structures and a fixed base.
```
/robot_codegen_energy/robot_chain_fixb_rotmat_energy_regressor.mw
/robot_codegen_dynamics/robot_chain_floatb_rotmat_dynamics_regressor.mw
```
#### Generating Matlab functions

The following shell script creates all functions automatically. Before that, the Maple worksheets have to have been run, so that the Matlab code has been exported.
```
robot_codegen_scripts/robot_codegen_matlab_varpar.sh
```

#### Generating the test functions

Test functions are created with the following script (and adapted to the robot in the process):
```
robot_codegen_scripts/testfunctions_generate.sh
```
### Testing the Matlab functions

The tests are started by running the created scripts with Matlab:
```
robot_codegen_testfunctions/robot_varpar_kinematics_test.m
robot_codegen_testfunctions/robot_varpar_invdyn_test.m
robot_codegen_testfunctions/robot_varpar_floatbase_test.m
robot_codegen_testfunctions/robot_varpar_simulink_test.m
robot_codegen_testfunctions/robot_varpar_fixbase_paramlin_test.m
robot_codegen_testfunctions/robot_compile_test.m
robot_codegen_testfunctions/robot_test_everything.m
```
No errors should occur when running the tests.

The script `run_examples.sh` generates and tests the code of all examples in `robot_codegen_definitions/examples` that it lists. It is suitable for checking the toolbox after changes.

### Systems with kinematic constraints (explicit representation) <a name="start_zwangsbed_expl"></a> 

Besides serial and branched kinematic structures, closed chains can be handled as well if the resulting kinematic constraints can be eliminated completely. This is described, e.g., in [SchapplerLilHad2019](#quellen) and [NakamuraGho1989](#quellen). [UdwadiaKal1992](#quellen), [ParkChoPlo1999](#quellen) and [Docquier2013](#quellen) deal with systems with constraints that are only considered by implicit equations. This is also supported by this toolbox and described in the next subsection.

The structure of a branched system is entered with MDH parameters in the file robot_env.
However, some MDH parameters are now no longer generalized coordinates of the system, but, e.g., time-dependent angles that depend on the generalized coordinates (described by the kinematic constraints).
The following files have to be created in addition so that the dynamics equations can be generated:

#### Adapting the definitions

The following refers to the robot_env:

Maple variables such as __theta__ and __d__ can now contain other time-dependent expressions besides the generalized coordinates __qJ_t__.
These have to be listed in two additional vectors __kintmp_t__ and __kintmp_s__.
__kintmp_t__ contains the time-dependent quantities of the substitution variables from __kintmp_s__.
Here, *kintmp* stands for temporary kinematics parameters. These parameters are substituted in the following. Constant kinematics parameters do not have to be listed separately.

#### Kinematic constraints

A Maple worksheet with the kinematic constraints in explicit form has to be created:
```
robot_codegen_constraints/%RN%_kinematic_constraints.mpl
robot_codegen_constraints/%RN%_kinematic_constraints.mw
```
In this worksheet, the expressions __kintmp_subsexp__, __kintmp_qs__ and __kintmp_qt__ are generated.
For the intermediate kinematics quantities from __kintmp_s__, these expressions insert terms that only depend on constant parameters and the generalized coordinates.
__kintmp_subsexp__ contains expressions for sine and cosine of the parameters from __kintmp_s__.
__kintmp_qs__ and __kintmp_qt__ contain expressions directly for __kintmp_s__ and __kintmp_t__.
Using __kintmp_subsexp__ can be computationally more efficient, because, e.g., rotation matrices often only contain sine and cosine of an MDH angle, which are then substituted directly.
Otherwise, the computation sine(arctan(...)) would be necessary.

#### Values of the kinematics parameters <a name="werte_kinematikparameter"></a> 

For the test functions to work, specific numerical values of the kinematics parameters have to be provided.
The constants have to be entered in the file 
```
robot_codegen_constraints/%RN%_kinematic_parameter_values.m
```
and have to initialize variables with the same names as the constants used in `%RN%_kinematic_constraints.mpl`,
e.g. __l1__, __l2__, ... for constant lengths.
If constants other than __a1__, ... have already been defined in the definition file robot_env, they have to be defined here as well.

If there are kinematic constraints, the parameters can generally not be chosen randomly for testing, because the kinematic constraints would be violated otherwise.
In addition, the limits of the joint angles of the minimal coordinates should be set in the file
```
robot_codegen_constraints/%RN%_kinematic_constraints_matlab.m
```
This ensures that the random joint configurations in the tests do not violate the constraints.

#### Examples

Examples of the implementation of constraints in explicit form can be found in the files for *KAS5m3* to *KAS5m6* (force assistance system 3rd arm).

#### Tests

Since systems with kinematic constraints can differ considerably, there is no automatic test (yet). The test script "%RN%_test_constr_dynamics.m" is generated automatically and can serve as a basis for own tests.

### Systems with kinematic constraints (implicit representation) <a name="start_zwangsbed_impl"></a> 

For robots with implicitly defined constraints, a file robot_env with information on the open tree structure without constraints and a file robot_env_IC have to exist in the folder robot_codegen_definitions. The latter only contains references to the names of the robots with open structure or with constraints eliminated by the explicit form.

The computation is done with the start argument --ic. If the open tree structure has already been computed, this step can be skipped with --not_gen_serial. The procedure is similar to that for parallel robots (see below).

To represent the constraints in implicit form, a worksheet with these constraints has to be created for the robot in question:

```
robot_codegen_constraints/%RN%_kinematic_constraints_implicit.mpl
robot_codegen_constraints/%RN%_kinematic_constraints_implicit.mw
```

Automatic detection of the constraints is not implemented yet.
So that the automatic detection of the constraints works in the future, the model should already follow the corresponding conventions, which are also given in [KhalilCre1997](#quellen) for Symoro+ and apply to openSYMORO [KhalilVijKhoMuk2014](#quellen) as well:
* the transformations in the MDH table contain real joints, cut joints and virtual cut frames (in this order)
* the cut frames are always at the end and are automatically assigned, in order, to the preceding cut joints.
* Therefore, the number of bodies **NL** and the number of joints **NJ** have to be adapted accordingly.

For each robot definition ("robot_env"), either implicit or explicit constraints should be defined. Both together generally do not make sense, even though it is possible in principle. Instead, different input files should be created for one robot kinematics (explicit and implicit), and their results should then be tested against each other.

#### Examples

Examples of the implementation of constraints in implicit form can be found in the files for *KAS5m7u* (force assistance system 3rd arm). The ending "u" after the robot name denotes the system without constraints ("u"), which is set up first. Further examples with the complete call of the toolbox are in the repository robsynth-serhybroblib ([GitHub](https://github.com/SchapplM/robsynth-serhybroblib), [LUH internal](https://gitlab.projekt.uni-hannover.de/imes-gruppe-robotik/serhybrob-mdl)).

### Parallel robots

For parallel robots, the file robot_env with the definitions (MDH parameters etc.) and the file robot_env_par with information on the parallel structure have to be created.
Examples can be found in robot_codegen_definitions/examples (prefix "P" for parallel and "S" for serial).

For the computation, the definition files computed above have to exist. The use for PKM is the same as for serial or hybrid robots, but the argument --parrob has to be passed so that the script also performs the parallel computations with robot_env_par.
If the dynamics of the serial chains has already been computed, this step can be skipped with --not_gen_serial.
The files of the dynamics computed earlier (save files from Maple and .sh definition files from the Bash) are then used.

The computation is based on [AbdellatifHei2009](#quellen), [Job2018_S759](#quellen).

### Further work

The function calls in the test scripts can be used as a template for further work.
For simpler calls, it is recommended to create wrapper functions in which the parameters (kinematics and dynamics) are provided by calling parameter functions.

#### Additional files  <a name="start_zusatzdateien"></a> 

If additional expressions of a system are to be exported, corresponding scripts can be stored in the folders
```
robot_codegen_additional/maple
robot_codegen_additional/scripts
robot_codegen_additional/templates
```
.
If the folder *scripts* contains a file *%RN%\_maple_additional_worksheet_list_%BASE%*, the Maple scripts in the folder *maple* that it refers to are run with the code generation. *%BASE%* denotes the method of representing the base. Possible values are *twist* or *eulxyz*. See the section [Model identifier](#benennung_modell).  
The file *%RN%_matlab_codegen_additional* in the folder scripts is run along with the Matlab function generation and can create Matlab functions from the generated Matlab code and from function templates in the folder *templates*.

Using these additional files is useful for performing the complete code generation of a system with one start script.
Examples are balance functions for bipedal robots or built-in spring-damper systems.


## Naming  <a name="benennung"></a> 

The individual parts of the file name are separated by underscores.

### Naming of the Maple files

General prefix: code generation for arbitrary robots
```
robot
```
Kind of kinematic chain
```
tree/chain
```
How the base is considered
```
floatb/fixb
```
Computation of the kinematics as a basis for further computations. So far, only the method rotmat is implemented.
```
rotmat/quat
```
Result of the worksheet
```
mdh_kinematics, velocity_linkframe, dynamics_worldframe, ...
```
### Naming of the Matlab files

The cryptic file names of the generated Matlab functions are explained in the following.
The cumbersome file names are necessary to distinguish functions that are created with different computation methods. If the file names become too cumbersome, renaming the generated files is recommended.
The cryptic abbreviations are necessary because the length of function names is limited to 63 characters.

Part 1: name of the robot. Set in the environment variable file robot_env

Part 2: function identifier

* coriolismat (matrix of the Coriolis and centrifugal forces)
* coriolisvec (joint torques of the Coriolis and centrifugal forces)
* energypot (potential energy)
* energykin (kinetic energy)
* gravload (joint torque resulting from gravitational load)
* inertia (mass matrix)
* inertiaD (time derivative of the mass matrix)
* invdyn (inverse dynamics: forces resulting from all dynamic effects)
  * invdynf: cut forces in the joints resulting from inverse dynamics
  * invdynm: cut moments in the joints
  * invdynJ: joint torques
  * invdynB: base reaction force and moment
* jacobig (geometric Jacobian: relation between translational and angular velocity and the velocities of the generalized coordinates)
* jacobigD (time derivative of the geometric Jacobian)
* jacobia (analytic Jacobian: instead of the angular velocity, the rotational part refers to the time derivative of the orientation representation, e.g. the time derivative of the Euler angles)
* jacobiaD (time derivative of the analytic Jacobian)
* jacobiR (derivative of the rotation matrix with respect to the joint angles)
* kinconstr_expl (explicit representation of kinematic constraints)
* kinconstr_expl_jacobian, kinconstr_expl_jacobianD (derivative of the explicit form of the kinematic constraints with respect to the generalized coordinates)
* kinconstr_impl (implicit representation of kinematic constraints). This function only serves as a check and always has to be zero
* kinconstr_impl_act_jacobian, kinconstr_impl_act_jacobianD (derivative of the implicit form of the kinematic constraints with respect to the coordinates of the active joints)
* kinconstr_impl_pas_jacobian, kinconstr_impl_pas_jacobianD (derivative of the implicit form of the kinematic constraints with respect to the coordinates of the passive joints)

Part 3: chain identifier

* J ("joint"; only effect on the joints, not on the base)
* JB ("joint-base"; effect of the base on the joints; for the mass matrix)
* B ("base"; only effect on the base)

Part 4: model identifier  <a name="benennung_modell"></a> 

* fixb (fixed-base model: orientation, velocity and acceleration of the base are not considered. Implies "joint" for some functions)
* floatb_twist  (floating-base model: velocity and acceleration of the base are considered, but not the orientation)
* floatb_eulxyz  (floating-base model: the orientation (Euler XYZ) and the time derivatives of the Euler angles are used for the base velocity and acceleration.)

Part 5: regressor form. 
To obtain the desired quantity, the output regressor vector or matrix has to be multiplied by the parameter vector.

* regmin (regressor based on minimal parameters) (see [GautierKhalil1990])
* reg2 (regressor based on parameter set 2) (see [GautierKhalil1988], [GautierKhalil1990])

Part 6: computation identifier

* s (function was created from symbolically generated code (sym) from Maple scripts, as opposed to "num")
* n (function was created numerically, e.g. only in Matlab, such as recursive Newton-Euler in Matlab).
* lag (the Lagrange method was used)
* new (the Newton-Euler method was used)
* CRB (composite rigid body algorithm from [Featherstone2008](#quellen). Method for computing the mass matrix)

Part 7: parameter identifier
Denotes which parameters are used as input of the function.
* vp1 (parameter set 1, variable parameters)
* vp2 (parameter set 2, variable parameters)
* mdp (minimal dynamics parameter vector; minimal grouping; see below)

Part 8:  identifier for variable parameters

All parameters have to be passed to the function (see function headers). Already included in vp1/vp2.

* vp (variable parameters as input)
* vr (the input is a variable regressor matrix, which itself contains both the kinematics parameters and the joint states)

Part 9: trajectory

* traj (the function call applies to a whole trajectory: all quantities that are otherwise time-dependent, such as q, qD, tau, x, are now time series with the time in the rows of the input matrix and the vector entries in the columns).

Part 10: compilation identifier

* mex (compiled functions (with the Matlab function `matlabfcn2mex`) run about 10 times faster)

Examples:
* lwr4p_gravloadJ_floatb_twist_slag_vp1
* lwr4p_energykin_floatb_twist_slag_vp2
* lwr4p_inertiaJ_regmin_slag_vp
* lwr4p_invdynJ_fixb_slag_vp2
* lwr4p_jacobiaD_floatb_twist_sym_varpar
* lwr4p_coriolismatJ_fixb_slag_vp1
* lwr4p_invdyn_floatb_eulxyz_nnew_vp1
* lwr4p_energypot_fixb_reg2_slag_vp

#### Parameters

* Parameter set 1 (par1). Mass, center of mass, inertia tensor about the center of mass ("physical parameters")
* Parameter set 2 (par2). Mass, first moment, inertia tensor about the coordinate origin ("inertial parameters")
* Minimal parameter set (mdp). Regrouping of parameter set 2 ("base parameters"; here, base does not denote the base of the robot, but the minimal representation of the parameters in the mathematical sense)

## Global variables in Maple

These variables should not be used in any Maple worksheet, because they are loaded from the result files of other worksheets. The variables are mainly created in the definition script (robot_tree_floatb_twist_definitions.mw).

Number of degrees of freedom (total, base and joints)

```
N
NQB
NQJ
```

Number of bodies
```
NL
```
Generalized coordinates
```
q_s, q_t
qD_s, qD_t
qDD_s, qDD_t
```
Generalized coordinates of the joints
```
qJ_s, qJ_t
qJD_s, qJD_t
qJDD_s, qJDD_t
```
Generalized coordinates of the base
```
X_base_t, X_base_s
V_base_t, V_base_s
VD_base_t, VD_base_s
```
MDH parameters
```
a, d, alpha, qoffset, b, beta, theta, v, sigma, mu
```
Dynamics parameters
```
M, r_i_i_Si, mr_i_i_Si, I_i_Si, I_i_i, PV2_mat, PV2_vec
```
## Folder and file structure <a name="ordnerstruktur"></a> 

For Maple worksheets, the incoming result files are shown with "<--" and the saved results with "-->".
For a moving base, files with floatb_twist or floatb_eulxyz are created, depending on the previous definition. Here, only the files with "twist" are named as an example.

Files:
* .mw Maple worksheets
* .mpl Maple text. Contains the same commands as the Maple worksheets, but without formatting. Adapted when the worksheets change. These files are necessary for running the computations with scripts from the command line.
* ..._maple.m Saved Maple expressions (Maple-internal, compressed format)
* ..._maple the same expressions as in the _maple.m files, but uncompressed (in Maple input format). Therefore readable by the user, but importing large expressions takes long. Rather serve to inform the user.
* ..._matlab.m Exported Matlab code
* proc_... Maple procedure (function definition as plain text, Maple input format)

From the section [Definitions](#ordner_definitionen) on, the order of the scripts corresponds to the order in which the scripts are run.

### Results of the code generation <a name="ergebnisordner"></a> 

The results of the code generation are stored in the folder "codeexport".
For each system, separate subfolders are created for temporary Maple and Matlab expressions ("tmp"), for finished Matlab functions ("matlabfcn"), for Simulink models and libraries ("simulink") and for test functions ("testfcn").
The latter three should then be copied, e.g., to a separate repository for the system in question. It makes sense to keep the folders as they are.
```
/codeexport/
  %RN%/tmp/
  %RN%/matlabfcn/
  %RN%/simulink/
  %RN%/testfcn/
```
The easiest way to get an overview of the results of the toolbox is through the unit tests in the folder testfcn.

Result files should not be edited manually, so that the changes are not overwritten when they are generated again.

### Coordinate transformation
```
/transformation
  proc_rotx
  proc_roty
  proc_rotz
  proc_trafo_mdh
  proc_transl
  proc_trotx
  proc_troty
  proc_trotz
```
### Helper functions
```
/helper
  proc_convert_s_t
  proc_convert_t_s
  transformation_print_parameter_names.m
  proc_MatlabExport
  proc_Lagrange1
  proc_LagrangeN
```
### Definitions <a name="ordner_definitionen"></a> 

The folder examples contains examples of the file robot_env.
```
/robot_codegen_definitions
  examples/
  robot_env
  robot_tree_base_parameter_transformations.mw
      <-- robot_env
      <-- minimal_parameter_vector_fixb_maple
      <-- minimal_parameter_vector_floatb_maple
  robot_tree_floatbase_twist_definitions.mw
      <-- robot_env
      --> robot_tree_floatb_definitions
      --> robot_tree_floatb_twist_definitions
  robot_tree_floatbase_eulxyz_definitions.mw
      <-- robot_env
      <-- robot_tree_floatb_twist_definitions
      --> robot_tree_floatb_definitions
      --> robot_tree_floatb_eulxyz_definitions
```
The following variables can be defined in the file robot_env:

* __NJ__: number of joints. This includes virtual joints and constant transformations that have their own entry in the MDH table.
* __NQJ__: number of minimal coordinates. To be set equal to __NJ__ for systems without constraints
* __NL__: number of bodies (optional). If there are (implicitly defined) constraints, more coordinate frames are defined than there are bodies. See [KhalilBen1995](#quellen), [BriotKha2015](#quellen). The base is counted as a body.
* __qoffset__, __theta__, __alpha__, __d__, __a__, __v__, __b__, __beta__. MDH parameters (see above)
* __sigma__, __mu__ (optional): properties of the joints. If not set, the joints are assumed to be revolute and actuated.
* __kintmp_t__, __kintmp_s__ (optional): additional time-dependent angles for kinematic constraints (which are not minimal coordinates).

The file is a Maple input. The variables therefore have to be defined with "__:=__" and each line has to end with "__:__".
Since the definitions are loaded in each Maple worksheet at the end of the initialization, default settings can be overwritten here, e.g. by defining the variables
* __codegen_opt__: (options: [2], 1, 0) The degree of code optimization for the export can be controlled, which increases the computation time of the generation (2 by default, less optimization with 1 or 0).
* __g_world__: by default, the gravity vector is defined by `g_world := <g1;g2;g3>:` (if the entry is omitted). Choosing `g_world := <0;0;g3>:`, e.g., models an upright robot. The names g1, g2, g3 have to be used.
* __user_M__: definition of mass parameters of the robot links. Can be used to set individual masses to zero in order to simplify the dynamics equations. Format as a Maple variable: `user_M := <0;M1;M2;0;M4>:` (individual masses should be named M1, M2, ...).
* __user_CoM__: set components of the center of mass to zero (e.g. due to symmetry). Example: `user_CoM := <<0;0;0>|<0;SY1;SZ1>|<SX2;SY2;0>>:` (components should be named SX1,... or, e.g., contain length parameters such as L1/2).
* __user_inertia__: set entries of the inertia tensor (about the center of mass) to zero. Example: `user_inertia := <<0;0;0;0;0;0>|<XXC1;0;0;YYC1;0;ZZC1>>:` (append further links in Maple syntax with `|`. Due to symmetry, e.g., products of inertia can be set to zero).

Further options are:
* __codegen_kinematics_opt__: (options: [true], false) With false, prevents the combination of parallel joints in robot_tree_floatb_rotmat_mdh_kinematics.mw; useful when eliminating kinematic constraints
* __codegen_kinematics_subsorder__: (options: [1], 2) (affects whether robot_tree_floatb_rotmat_mdh_kinematics.mw performs the substitution of the dependent joints, if there are corresponding kinematic constraints, before (1) or after (2) computing the overall transformation matrix).
* __codegen_jacobi__: (options: [3], 2, 1) Controls the extent of the Matlab code generation for Jacobians. 3: everything (time derivatives, rotation matrix), 2: no time derivatives, 1: no rotation-matrix Jacobian. This option can be used if computing the Jacobian takes very long.
* __simplify_options__: settings for using the simplify command to simplify symbolic expressions. Default: `simplify_options:=Vector(10,-1):`. Each entry of the vector is assigned a switch for a group of Maple worksheets: 1=constraints, 2=kinematics, 3=kinematics_com, 4=velocity, 5=acceleration, 6=energy, 7=energy_regressor, 8=lagrange, 9_dynamics, 10=dynamics_regressor. With value 1, the simplify command is used; with value 0, it is not. With -1, the default settings defined in the respective worksheet are used. In general, the mode is only used for systems with kinematic constraints. Without constraints there are mixed advantages and disadvantages, with longer computation time and dangerously high memory consumption. Setting 0 (mainly for debugging or for very complex systems) makes the Maple generation faster, but the Matlab code export tends to take longer. For some worksheets, values such as 2 and 3 are defined, which perform more extensive simplifications. The extent of the symbolic simplifications is determined by empirically found limits beyond which Maple hangs or the command rather makes things worse.
* __dynpar_minimization_linsolve__: setting whether the minimal parameters are to be found by an analytical method. If the computational effort becomes too high, `dynpar_minimization_linsolve:=false:` can be set. Then, no parameter minimization is performed for systems with branched kinematics or kinematic constraints. With `dynpar_minimization_linsolve:=true:`, the analytical computation is also performed if the geometric one would be possible (for serial chains). If not set, the suitable method is chosen automatically.
* __compute_momenta__: activates, via `compute_momenta:=true:`, the computation of momentum functions (momentum, angular momentum, derivative, CMM, ZMP) used for balance dynamics. Deactivated by default if not set.

Note that it is easiest to insert only symbolic expressions into the Maple vectors that have the same name as the vector element itself, i.e. __a1__, __a2__ in __a__, __d1__, __d2__ in __d__, __qoffset3__, __qoffset4__ in __qoffset__ and so on. In addition, zeros and angles ("__Pi__", capitalized) can be inserted (simplifies the results).
If the geometry parameters are to be named differently (e.g. __l1__, __l2__), the hints in the section [Values of the kinematics parameters](#werte_kinematikparameter) have to be followed.
In principle, care has to be taken that no variable name is used twice, e.g. a length __d__ with the same name as the vector of all MDH lengths __d__.

Positive example of the definition:
```
d := Matrix(7,1,[l1,0,l2,0,l3,0,0]):
qoffset := Matrix(7,1,[0, -(1/2)*Pi, qoffset3, qoffset4, 0, 0, 0]):
```

### Explicit kinematic constraints

The scripts for *explicit* kinematic constraints have to be created by the user, because each system is different.
Robot-specific scripts have to start with the name of the robot (here the placeholder *%RN%*).
General computations based on the constraints are performed afterwards.
The scripts serve to eliminate dependent variables directly, so that the Lagrange formalism can be computed in the independent coordinates. It is also possible to define implicit kinematic constraints. See further below.
The folder examples contains examples of the file %RN%_kinematic_constraints.mw.
```
/robot_codegen_constraints
  examples/
  %RN%_kinematic_constraints.mw
      <-- robot_env
      --> kinematic_constraints_maple_inert
  robot_kinematic_constraints_calculations.mw
      <-- robot_env
      <-- kinematic_constraints_maple_inert
  %RN%_kinematic_parameter_values.m
  %RN%_kinematic_constraints_matlab.m
```
### Kinematics

Positions (coordinate frames, centers of mass), velocities, Jacobians. See the chapters on kinematics and the Jacobian in [OrtmaierRobI](#quellen).
```
/robot_codegen_kinematics
  robot_tree_floatb_rotmat_mdh_kinematics.mw
      <-- robot_env
      <-- robot_tree_floatb_definitions
      <-- (kinematic_constraints_maple_inert)
      --> robot_kinematics_rotmat_maple.m
  robot_tree_floatb_rotmat_kinematics_com_par1.mw
      <-- robot_env
      <-- robot_tree_floatb_definitions
      <-- robot_kinematics_rotmat_maple.m
      --> robot_kinematics_com_worldframe_floatb_par1_maple.m
  robot_tree_floatb_rotmat_velocity_worldframe_par1.mw
      <-- robot_env
      <-- robot_tree_floatb_definitions
      <-- robot_kinematics_rotmat_maple.m
      <-- robot_kinematics_com_worldframe_floatb_par1_maple.m
      --> robot_velocity_worldframe_floatbase_twist_par1_maple.m
  robot_tree_floatb_twist_rotmat_velocity_linkframe.mw
      <-- robot_env
      <-- robot_tree_floatb_definitions
      <-- robot_kinematics_rotmat_maple.m
      --> robot_velocity_worldframe_floatb_twist_maple.m
  robot_tree_rotmat_jacobian_baseframe.mw
      <-- robot_env
      <-- robot_tree_floatb_definitions
      <-- robot_kinematics_rotmat_maple.m
      <-- robot_velocity_worldframe_floatb_twist_maple.m
```
### Implicit kinematic constraints

The scripts for *implicit* kinematic constraints also have to be created by the user. The results of the kinematics are used for the implicit constraints, e.g. to close vector loops. The robot-specific scripts also have to start with the name of the robot (placeholder *%RN%*).
As for the explicit constraints, general computations follow, e.g. for gradient matrices of the constraints.
Implicit constraints should only be specified for the models of the open tree structure.
See also [KhalilBen1995](#quellen), [Docquier2013](#quellen), [DoThanhKotHeiOrt2009b](#quellen)
The folder examples contains examples of the file %RN%_kinematic_constraints_implicit.mw.
Further examples can be found in the repository robsynth-serhybroblib ([GitHub](https://github.com/SchapplM/robsynth-serhybroblib), [LUH internal](https://gitlab.projekt.uni-hannover.de/imes-gruppe-robotik/serhybrob-mdl)).

```
/robot_codegen_constraints
  examples/
  %RN%_kinematic_constraints_implicit.mw
      <-- robot_env
      <-- robot_kinematics_rotmat_maple.m
      --> kinematic_constraints_implicit_maple.m
  robot_kinematic_constraints_calculations_implicit.mw
      <-- robot_env
      <-- robot_tree_floatb_definitions
      <-- kinematic_constraints_implicit_maple.m
```
### Energy

Computes the energy of the system in different representations. See the chapter on dynamics in [OrtmaierRobI](#quellen) and [KhalilDom2002](#quellen).
```
/robot_codegen_energy
  robot_tree_floatb_rotmat_energy_worldframe_par1
      <-- robot_env
      <-- robot_tree_floatb_definitions
      <-- robot_kinematics_rotmat_maple.m
      <-- robot_kinematics_com_worldframe_floatb_par1_maple.m
      <-- robot_velocity_worldframe_floatbase_twist_par1_maple.m
      --> robot_energy_potential_floatb_worldframe_par1_maple.m
      --> robot_energy_kinetic_floatb_worldframe_par1_maple.m
  robot_tree_floatb_rotmat_energy_worldframe_par2.mw
      <-- robot_env
      <-- robot_tree_floatb_definitions
      <-- robot_kinematics_rotmat_maple.m
      <-- robot_kinematics_com_worldframe_floatb_par1_maple.m
      --> robot_energy_potential_floatb_worldframe_par2_maple.m
  robot_tree_floatb_rotmat_energy_linkframe_par2.mw
      <-- robot_env
      <-- robot_tree_floatb_definitions
      <-- robot_kinematics_rotmat_maple.m
      <-- robot_velocity_worldframe_floatb_twist_maple.m
      --> robot_energy_kinetic_floatb_linkframe_par2_maple.m
  robot_chain_fixb_rotmat_energy_regressor.mw
      <-- robot_env
      <-- robot_tree_floatb_definitions
      <-- robot_energy_potential_floatb_worldframe_par2_maple.m
      <-- robot_energy_kinetic_floatb_linkframe_par2_maple.m
      --> minimal_parameter_vector_fixb_maple
      --> energy_kinetic_fixb_regressor_minpar_maple.m
      --> energy_potential_fixb_regressor_minpar_maple.m
  robot_chain_floatb_rotmat_energy_regressor.mw
      <-- robot_env
      <-- robot_tree_floatb_definitions
      <-- robot_energy_potential_floatb_worldframe_par2_maple.m
      <-- robot_energy_kinetic_floatb_linkframe_par2_maple.m
      --> minimal_parameter_vector_floatb_maple
      --> energy_kinetic_floatb_regressor_minpar_maple.m
      --> energy_potential_floatb_regressor_minpar_maple.m
```

### Dynamics

Computes the dynamics. See the chapter on dynamics in [OrtmaierRobI](#quellen). For the computation of the regressor form see [KhalilDom2002](#quellen).

Computation with the Lagrange formalism:
```
/robot_codegen_dynamics
  robot_tree_floatb_rotmat_lagrange_worldframe_par12.mw
      <-- robot_env
      <-- robot_tree_floatb_definitions
      <-- robot_energy_potential_floatb_worldframe_par1_maple.m
      <-- robot_energy_kinetic_floatb_worldframe_par1_maple.m
      --> robot_lagrange_..._maple.m
  robot_tree_floatb_rotmat_dynamics_worldframe_par12.mw
      <-- robot_env
      <-- robot_tree_floatb_definitions
      <-- robot_lagrange_..._maple.m
  robot_chain_floatb_rotmat_dynamics_regressor.mw
      <-- robot_env
      <-- robot_tree_floatb_definitions
      <-- energy_kinetic_fixb_regressor_minpar_maple.m
      <-- energy_potential_fixb_regressor_minpar_maple.m
```

Computation of the dynamics with the Newton-Euler method:
```
/robot_codegen_kinematics
  robot_tree_acceleration_mdh_angles.mw
      <-- robot_env
      <-- velocity_mdh_angles_maple.m
      --> acceleration_mdh_angles_maple.m
  robot_tree_floatb_rotmat_acceleration_linkframe.mw
      <-- robot_env
      <-- velocity_mdh_angles_maple.m
      <-- acceleration_mdh_angles_maple.m
      <-- kinematics_rotmat_maple.m
      <-- velocity_linkframe_floatb_twist_maple.m
      --> acceleration_linkframe_floatb_twist_maple.m
/robot_codegen_dynamics
  robot_tree_fixb_dynamics_NewtonEuler_linkframe_par12.mw
      <-- robot_env
      <-- robot_tree_floatb_definitions
      <-- kinematics_rotmat_maple.m
      <-- velocity_worldframe_floatb_twist_maple.m
      <-- velocity_mdh_angles_maple.m
      <-- acceleration_mdh_angles_maple.m
      <-- acceleration_linkframe_floatb_twist_maple.m
      --> invdyn_floatb_twist_NewtonEuler_linkframe_maple.m
  robot_chain_fixb_rotmat_NewtonEuler_regressor.mw
      <-- invdyn_floatb_twist_NewtonEuler_linkframe_maple.m
```

### Parallel robots

Run the following worksheets one after the other, after the inverse dynamics of one leg has already been computed with the known procedure:

Normal form:

```
/robot_codegen_parallel
  robot_para_definitions.mw
  robot_para_rotmat_kinematics.mw
  robot_para_plattform_rotmat_dynamics.mw
  robot_para_rotmat_projection_dynamics.mw
  robot_para_rotmat_projection_dynamics_export.mw
```

Regressor form:

```
/robot_codegen_parallel
  robot_para_definitions.mw
  robot_para_rotmat_kinematics.mw
  robot_para_plattform_rotmat_dynamics_regressor.mw
  robot_para_rotmat_projection_dynamics_regressor.mw
  robot_para_rotmat_projection_dynamics_regressor_export.mw
```

Special inputs for the parallel-robot definition file `robot_codegen_definitions/robot_env_par`:  
* Analogous (and in addition) to the options `user_M`, `user_CoM` and `user_inertia` [(see above)](#ordner_definitionen), simplified mass and inertia parameters can (optionally) be specified for the mobile platform of the PKM. This simplifies the dynamics functions and reduces the number of parameters. The input has to use the following variable names: `user_M_plf := MP:`, `user_CoM_plf := <SXP;SYP;SZP>:` and `user_inertia_plf := <XXCP;XYCP;XZCP;YYCP;YZCP;ZZCP>:`. Individual terms can be set to zero.
* `codeexport_invdyn`, `codeexport_corvec`, `codeexport_grav`, `codeexport_inertia`: these options can only be set to false in order to prevent a (possibly too time-consuming) generation of the corresponding dynamics terms. Otherwise, all terms are generated by default. Setting them to `true` does not make sense, because the terms would be computed twice. 

### Additional files

The scripts have to be created by the user, depending on the system.
See the description in [Additional files](#start_zusatzdateien).
```
/robot_codegen_additional/scripts
  %RN%_codegen_matlab_additional_varpar.sh
  %RN%_maple_additional_worksheet_list
```

### Scripts for generating Matlab functions

Root folder for scripts
```
/robot_codegen_scripts
```
Temporary files for creating Matlab functions.
Contains variable definitions and declarations
```
/robot_codegen_scripts/tmp
```
Text blocks for function headers:
```
/robot_codegen_scripts/tmp_head
  robot_matlabtmp_convert_par2_MPV_fixb.head.m
  robot_matlabtmp_coriolisvec_joint_floatb_par1.head.m
  ...
```
Template functions that are generated individually for each robot:
```
/robot_codegen_scripts/templates_num
  robot_jacobig_mdh_num.m.template
  robot_jacobigD_mdh_num.m.template
  robot_jacobig_cutforce_mdh_num.m.template
  ...
```
Generating these template functions allows compiling them and calling them very efficiently (e.g. also in Simulink). 
Further functions can be added here. Some of these template functions are versioned in the robotics repository. 
These files from the folder `kinematics` there, such as `robot_constr2.m.template`, `robot_constr2grad.m.template` and `robot_invkin_eulangresidual.m.template`, are copied automatically to the folder `templates_num` by scripts. 
Creating symbolic links manually is not necessary.

# References <a name="quellen"></a> 

* [KhalilKle1986] Khalil, W. and Kleinfinger, J.-F.: "A new geometric notation for open and closed-loop robots" (1986), [doi:10.1109/robot.1986.1087552](https://doi.org/10.1109/robot.1986.1087552) <a name="KhalilKle1986"></a> 
* [Featherstone2008] Featherstone, R.: "Rigid Body Dynamics Algorithms" (2008), [doi:10.1007/978-1-4899-7560-7](https://doi.org/10.1007/978-1-4899-7560-7) <a name="Featherstone2008"></a> 
* [GautierKhalil1988] "A Direct Determination of Minimum Inertial Parameters of Robots" (1988) <a name="GautierKhalil1988"></a> 
* [GautierKhalil1990] "Direct Calculation of Minimum Set of Inertial Parameters of Serial Robots" (1990), [doi:10.1109/70.56655](https://doi.org/10.1109/70.56655) <a name="GautierKhalil1990"></a> 
* [NakamuraGho1989] Nakamura, Yoshihiko and Ghodoussi, Modjtaba: "Dynamics computation of closed-link robot mechanisms with nonredundant and redundant actuators" (1989), [doi:10.1109/70.34765](https://doi.org/10.1109/70.34765) <a name="NakamuraGho1989"></a> 
* [ParkChoPlo1999] Park, FC and Choi, Jihyeon and Ploen, SR: "Symbolic formulation of closed chain dynamics in independent coordinates", [doi:10.1016/S0094-114X(98)00052-4](https://doi.org/10.1016/S0094-114X%2898%2900052-4) <a name="ParkChoPlo1999"></a> 
* [UdwadiaKal1992] Udwadia, Firdaus E and Kalaba, Robert E: "A new perspective on constrained motion" (1992), [doi:10.1098/rspa.1992.0158](https://doi.org/10.1098/rspa.1992.0158) <a name="UdwadiaKal1992"></a> 
* [Docquier2013] Docquier, Nicolas and Poncelet, Antoine and Fisette, Paul: "ROBOTRAN: a powerful symbolic generator of multibody models" (2013), [doi:10.5194/ms-4-199-2013](https://doi.org/10.5194/ms-4-199-2013) <a name="Docquier2013"></a> 
* [DoThanhKotHeiOrt2009b] Do Thanh, Trung and Kotlarski, Jens and Heimann, Bodo and Ortmaier, Tobias: "On the inverse dynamics problem of general parallel robots" (2009), [doi:10.1109/ICMECH.2009.4957202](https://doi.org/10.1109/ICMECH.2009.4957202)
* [OrtmaierRobI] Ortmaier, Tobias: "Skript zur Vorlesung Robotik I" (lecture notes)
* [KhalilBen1995] Khalil and Bennis: "Symbolic calculation of the base inertial parameters of closed-loop robots" (1995), [doi:10.1177/027836499501400202](https://doi.org/10.1177/027836499501400202)
* [BriotKha2015] Briot, Sébastien and Khalil, Wisama: "Dynamics of Parallel Robots" (2015), [doi:10.1007/978-3-319-19788-3](https://doi.org/10.1007/978-3-319-19788-3)
* [KhalilDom2002] W. Khalil and E. Dombre: "Modeling, Identification and Control of Robots" (2002), [doi:10.1016/B978-1-903996-66-9.X5000-3](https://doi.org/10.1016/B978-1-903996-66-9.X5000-3)
* [KhalilCre1997] Khalil, Wisama and Creusot, Denis: "SYMORO : A system for the symbolic modelling of robots" (1997), [doi:10.1017/S0263574797000180](https://doi.org/10.1017/S0263574797000180)
* [KhalilVijKhoMuk2014] Khalil, W. and Vijayalingam, A. and Khomutenko, B. and Mukhanov, I. and Lemoine, P. and Ecorchard, G.: "OpenSYMORO: An open-source software package for Symbolic Modelling of Robots" (2014), [doi:10.1109/AIM.2014.6878246](https://doi.org/10.1109/AIM.2014.6878246)
* [AbdellatifHei2009] Abdellatif, H. and Heimann, B.: Computational efficient inverse dynamics of 6-DOF fully parallel manipulators by using the Lagrangian formalism (2009), [doi:10.1016/j.mechmachtheory.2008.02.003](https://doi.org/10.1016/j.mechmachtheory.2008.02.003)
* [Job2018_S759] Job, T.D. (student thesis; supervisor Moritz Schappler): Implementierung einer strukturunabhängigen Dynamikmodellierung für parallelkinematische Maschinen (2018)
* [SchapplerLilHad2019] Schappler, M., Lilge, T., Haddadin, S.: Kinematics and Dynamics Model via Explicit Direct and Trigonometric Elimination of Kinematic Constraints, Proc. of the 15th IFToMM World Congress (2019), [doi:10.1007/978-3-030-20131-9_311](https://doi.org/10.1007/978-3-030-20131-9_311)
  * Code: [robsynth-paper_iftommwc2019_dynamics_hybridrobots](https://github.com/SchapplM/robsynth-paper_iftommwc2019_dynamics_hybridrobots)
* [SchapplerJobOrt2021] Schappler, M., Job, T.-D., Ortmaier, T.: A Maple Toolchain for Rigid Body Dynamics of Serial, Hybrid and Parallel Robots, Maple in Mathematics Education and Research (2021), [doi:10.1007/978-3-030-81698-8_23](https://doi.org/10.1007/978-3-030-81698-8_23) <a name="SchapplerJobOrt2021"></a> 
  * Code: [robsynth-paper_maple2020](https://github.com/SchapplM/robsynth-paper_maple2020)

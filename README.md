# five-axis-cnc Inverse Kinematics


Analytical inverse kinematics and tool center point (TCP) compensation for a five-axis XYZAC head–head milling machine with a gantry configuration. The program is written in C++17 and uses an editable JSON configuration for the target, user coordinate system and machine calibration. 

The maximum tool length is 300 mm.



## 1. Problem statement

Given:
 - a target tool-tip position in the user coordinate system (UCS),
 - the commanded A and C rotary angles,
 - the position and orientation of the UCS relative to the machine coordinate system (MCS),
 - the tool length,
 - the calibrated rotary pivot offsets.
Calculate:
-  the corresponding five machine joint positions:


```text
Input:  TCP position (x, y, z) in UCS; A, C motor commands;
        UCS translation and rotation; tool length; calibration.
Output: X, Y, Z in mm; A, C in degrees.
```


## 2.Assumptions

The following assumptions were adopted to solve the inverse kinematics problem based on the provided machine description and calibration parameters:

- The C-axis carries the A-axis, C rotates around the Z-axis, while A rotates around the local X-axis of the C assembly.
- The workpiece remains stationary relative to the machine base.
- The user frame rotations are applied around the fixed machine frame axes in the order X, Y, Z.
- The supplied A and C angles are the rotation angle, so they are the direct motor commands, otherwise we need to apply the machine-to-user frame rotaion. 
- The unspecified offsets OFF_Z_C and OFF_X_A are assumed to be zero.
- A fixed translational offset between the A-axis pivot and the tool mounting point is included in the model and expressed in the local A-axis coordinate frame, This offset is initially set to zero because no calibration measurements are provided.


- Mechanical joint limits and collision constraints are not considered (no provided specs)
- At zero rotary angles, the tool points along negative Z.
- Given that the A-axis as hanging off the C-axis, and assuming that the positive Z-axis points upwards, the supplied positive value of OFF_Z_A is interpreted as the magnitude of a downward displacement. Therefore, it is represented as a negative Z offset in the kinematic model.



## 3. Build and Run

Requirements: a C++17 compiler, CMake, and nlohmann/json.

### On Ubuntu:


#### Clone the repository

```bash
git clone https://github.com/yazanmaalla/five-axis-cnc.git
cd five-axis-cnc
```

#### Install the dependencies:

```bash
sudo apt update
sudo apt install -y $(<requirements.txt)
```

or manually::

```bash
sudo apt update
sudo apt install build-essential cmake nlohmann-json3-dev
```
#### Build and run
From the project root :
reads the configuration files in `/config/`:

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel
./build/main
```
To use different configurations:

```bash
./build/main path/to/input.json path/to/calibration.json
```


### Windows


Install the JSON library using vcpkg:

```powershell
vcpkg install nlohmann-json:x64-windows
```

Clone the repository:

```powershell
git clone https://github.com/yazanmaalla/five-axis-cnc.git
cd five-axis-cnc
```



Build and run from the project root using PowerShell
(replace `C:/vcpkg` with your vcpkg installation path):

```powershell
cmake -S . -B build -A x64 -DCMAKE_TOOLCHAIN_FILE=C:/vcpkg/scripts/buildsystems/vcpkg.cmake
cmake --build build --config Release
.\build\Release\main.exe
```

To use different configuration files:

```powershell
.\build\Release\main.exe path/to/input.json path/to/calibration.json
```








## 4. Mathematical solution

The kinematic chain is `M → J → C → A → TCP`.
where M is the machine frame, J is the XYZ reference point, and C and A are the rotary pivots. U denotes the user frame.

1. Transform the desired TCP from U into M:

   `pM = Rz(gamma) * Ry(beta) * Rx(alpha) * pU + tMU`

   WHere `pU` is the input TCP position in U and `tMU` is the U origin in M. The functions `rotX()`, `rotY()` and `rotZ()` perform the elementary rotations.

2. Preserve the commanded rotary angles: `Am = A_input`, `Cm = C_input`.
3. Calculate the tool direction: `k = Rz(Cm) * Rx(Am) * (0, 0, -1)`.
4. Calculate the displacement from J to the TCP:

   ```text
   dC = (OFF_X_C, OFF_Y_C, 0)
   dA = (0, OFF_Y_A, OFF_Z_A)
   dMount = (OFF_X_MOUNT, OFF_Y_MOUNT, OFF_Z_MOUNT)
   dTool  = (0, 0, -L)
   g = dC + Rz(C)*dA + Rz(C)*Rx(A)*(dMount + dTool)

   ```
`L` is the tool length.
5. Solve the linear inverse kinematics: `qXYZ = pM - g`.
6. Checking step: reconstruct the TCP with forward kinematics: `pFK = qXYZ + g`.

The output is `(Xm, Ym, Zm, Am, Cm)`.








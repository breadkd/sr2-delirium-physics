# Saints Row 2 native host

The host accepts two 32-bit executable files from the tested Steam build 1076239. Their game code and data are identical. Four bytes in the PE header differ between them. The loader checks the complete file's SHA-256 and verifies its affected call sites in memory at startup.

| PE large-address flag | Executable SHA-256 |
| --- | --- |
| Enabled | `7D119931C7356A534F7A1B903DD6F920E417249D128438E939EDB35B0DC2F244` |
| Disabled | `473FA71D11A9873165D0F56CD88AF448D0D4398120C83AC29547033E80BEE422` |

## Check the executable

Run these commands from the repository root with CMake, a Visual Studio x86 C++ toolchain and the Windows SDK.

```powershell
cmake -S host -B build/host -A Win32
cmake --build build/host --config Release --target sr2_verify_build
& .\build\host\Release\sr2_verify_build.exe 'C:\Program Files (x86)\Steam\steamapps\common\Saints Row 2\SR2_pc.exe'
```

The checker returns 0 for the matching game file, 1 for another build and 2 for a read or invocation error. The complete project links the game adapter into `SR2Delirium.asi`. Ultimate ASI Loader calls the exported `InitializeASI`. The first host log entry records the build check. A later entry reports when the adapter has registered. Per-character pose readback appears after a character enters simulation. The host writes these entries to `%LOCALAPPDATA%\SR2Delirium\host.log`. [ASI plugin entry points](https://github.com/ThirteenAG/Ultimate-ASI-Loader#writing-plugins)

## Stage a test copy

Download the x86 `Ultimate-ASI-Loader-NoPDB.zip` from v10.0.5 and extract `dinput8.dll`. The release archive has SHA-256 `2E53D6029936F0BB8BEBBDD456ED7038E8F741EC2725E126ED4C9AD0DD31D96A`. The staging command checks the extracted DLL as well. Saints Row 2 imports DirectInput 8 and the existing SR2 mod ecosystem uses that x86 loader. [Loader release](https://github.com/ThirteenAG/Ultimate-ASI-Loader/releases/tag/v10.0.5) · [SR2 mod installation example](https://www.saintsrowmods.com/forum/threads/sr2-luaextended.24976/)

```powershell
.\host\Stage-GameTest.ps1 -GameDirectory $game -Destination $newTestDirectory -LoaderPath $loader -PackageDirectory $package
```

Set `$package` to the release directory containing `scripts\SR2Delirium.asi` and its runtime dependencies. The command copies the game files to a new directory, overlays that package and stages the loader. Allow enough disk space for a complete game copy. Deleting the test directory removes those staged files. The game still uses its normal Windows profile for saves and settings. Use a separate test save for gameplay checks.

## World collision

The host samples the native world around each active character in six directions. Its all-hit ray query excludes people, vehicles and moving or keyframed props from static terrain. Nearby surface samples produce floor, ramp and ceiling triangles and two-sided wall slabs. The sampler refines cells at boundaries to 17.5 cm. Moving cars and props use oriented bounds from their actual Havok collision shapes, plus linear and angular velocities. This approximates curved vehicles, narrow details and gaps smaller than the sampling interval.

SR2 returns the same thin pavement triangle with opposite normals when probed from above and below. The host checks the reverse ray and emits the side facing the ragdoll. When two ragdolls need opposite sides of the same deck, overlapping coplanar triangles receive 8 cm of simulated thickness beneath the native top. The test checks the footprint against adjacent triangles and separate floor levels.

While the local player walks or runs, the host sweeps both the Havok controller and the animated lower legs and shoes against each ragdoll's fitted limbs. It reads the left and right calf, ankle and toe from the current game model. These landmarks set each contact segment's position, length and thickness. A 30 Hz animation update spreads its measured motion across the 60 Hz physics steps. Each struck limb receives one impulse from its strongest contact. The host log identifies the controller, shoe or shin responsible. Missing bones, a changed rig or a teleport clear the affected sweep. Standing beside a resting body or walking past it with clearance produces no push.

Each moving body retains its SDK box index as traffic enters and leaves the area. After a body leaves, its contact index and last velocity stay available for one second of simulation so Delirium can report a delayed hit against the original game object. A ragdoll falling over open air or deep water keeps simulating when the local probe finds no solid surface.

The host queries the game's streamed water volumes and wave height at the current pelvis. It sends the resulting surface height to the SDK before each step. The native rigid-body callback at `0x720024` uses the same query at `0x728800`. An open-water game test recorded SDK flotation at native surface heights of −6.035 m and −5.936 m. A dry-land retake and a separate x86 SDK test exercised clearing the water state.

Static checks on the supported executable located the ragdoll ray call at `0x71394A`, its filter layer `0x5D`, the x86 result packing at `0x6F5ED0` and its 60-byte output records. The shape bounds call at `0xD81C22` uses vtable slot 7. The reference notes and Delirium SDK document the native physics system and the contact geometry consumed by the solver. [SR2 physics world analysis](https://github.com/16austin16/SR2-Decomp/blob/d849e7942ec022a95a050ce0b1c9dfbf04d32262/docs/analysis/53_physics_world_objects.md) · [Delirium modding guide](https://github.com/PVCPC/delirium-physics/blob/main/docs/modding.md)

In the tested game build, a player knockdown supplied 132 terrain triangles and 13 wall slabs to the x86 SDK. A separate collision test used the same SDK and locally unlocked GTA IV data to query eight stair treads, an opening, a floor and a ceiling. The loader, mesh submission and observed game pose have separate log messages so each can be checked independently.

In a scripted street test, Delirium registered two impacts on the same NPC from the same moving SUV at 4.528 and 3.529 m/s. The game separately reported that the target was ragdolled and the SUV was moving.

### Reproduce the road-support regression

The test reconstructs one-sided and two-sided pavement at −3.999 m, including a pelvis grid cell below the road, an overhead deck, a lower street and an opening. It checks the continuous crossing guard and steps a dead character for 30 simulated seconds. The player tests cover walking and running contact, an animated shoe striking beyond the controller, a 30 Hz animation sampled at 60 Hz, idle animation, missing LOD bones, near misses and teleports. From the repository root, after configuring `build/mod`, run the following commands with the same private data directory as the mod.

```powershell
cmake --build build/mod --config Release --target sr2_verify_terrain
& .\build\mod\host\Release\sr2_verify_terrain.exe $gtaIVExe $privateData
```

# Delirium Physics for Saints Row 2

Delirium Physics brings active ragdolls to the Windows PC version of Saints Row 2. Players and NPCs try to keep their balance, brace for falls and react to punches, gunshots, explosions and moving vehicles. You can push a fallen NPC by walking into them, or press **F10** on foot to try balancing your own character. The integration has been tested in single-player with Saints Row 2: Juiced 9.3.2.

## Install on Windows

You need a supported Steam copy of Saints Row 2 and your own PC installation of **Grand Theft Auto IV**, version **1.2.0.59** or **1.0.8.0**. The installer prepares Delirium's character data from your GTA IV installation. The first setup downloads the exporter and needs an internet connection.

1. Download **`SR2Delirium-Win32.zip`** from the latest release. [Download the Windows mod](https://github.com/breadkd/sr2-delirium-physics/releases/latest)
2. Close Saints Row 2. Extract the ZIP to a folder, then open PowerShell in that folder. You should see `Manage-Mod.ps1` and `Install.md` there.
3. Run the command below for a default Steam installation. If your Steam library is elsewhere, replace the path with the folder containing `SR2_pc.exe`. If you already have a working ASI loader, omit `-InstallLoader`.

```powershell
.\Manage-Mod.ps1 -GameDir 'C:\Program Files (x86)\Steam\steamapps\common\Saints Row 2' -InstallLoader
```

4. If GTA IV is in a different Steam library, add `-GtaIV 'D:\Games\GTAIV'` to the same command, using the folder that contains your `GTAIV.exe`.
5. Start Saints Row 2, load a single-player save and press **F10** while standing or walking. Your character will try to balance before SR2 returns control.

To update, close the game and run `Manage-Mod.ps1` from the new Windows ZIP with the same game directory. To remove the mod, close the game and run the following command, adjusting the path for your Steam library.

```powershell
.\Manage-Mod.ps1 -GameDir 'C:\Program Files (x86)\Steam\steamapps\common\Saints Row 2' -Uninstall
```

The install guide also covers script permissions, the x86 Visual C++ runtime and manual installation. [Full installation and removal guide](packaging/Install.md)

## How ragdolls work

At takeover the mod fits Delirium's 21 body parts to the character's current animated pose, transfers the limb velocities, and gives the solver control of the model and the game's eleven collision bodies. Active characters share a 60 Hz physics clock. SR2 still decides health, weapon damage, death, recovery animations and despawning. The player keeps normal on-foot controls until SR2 puts them into a ragdoll.

When a car hits a standing pedestrian, SR2 handles the initial impact and damage. Once Delirium takes over, the moving car pushes the pedestrian through Delirium's solver. SR2's chassis and suspension ignore the rigid bodies that mirror the Delirium pose, so the wheels can reach the pavement beneath the pedestrian.

Walk or run into a ragdolled NPC to push the body at the point of contact. The mod tracks the player's on-foot collision shape, animated shoes and shins against the NPC's moving limbs. Dead NPCs can settle and wake again on contact while they occupy one of SR2's ragdoll slots. SR2 can reclaim those slots as more characters fall. The character model and its collision bodies share an interpolated pose between Delirium's physics updates.

## Ragdoll on command

Press **F10** while on foot to give Delirium control of your character for about six seconds. On the ground, your character tries to keep their feet and carries their existing speed into the simulation. Try it while walking or running to see them adjust their stance. In midair they brace for the fall. SR2 handles recovery. Release F10 before pressing it again.

To change the binding, edit `RagdollKey` under `[Delirium]` in the game's `SR2Delirium.ini` and restart SR2. The default is `121` for F10. Use `0` to turn the shortcut off. [Windows virtual-key codes](https://learn.microsoft.com/en-us/windows/win32/inputdev/virtual-key-codes)

## Compatibility

The current build targets the Windows executable used with Saints Row 2: Juiced 9.3.2. The two listed executable files have identical game code and data. They differ only in the Windows large-address-aware flag and the executable checksum. The loader checks the executable's SHA-256 and the live physics and pose call sites before activating.

```text
Large-address-aware     7D119931C7356A534F7A1B903DD6F920E417249D128438E939EDB35B0DC2F244
Original header flags   473FA71D11A9873165D0F56CD88AF448D0D4398120C83AC29547033E80BEE422
```

Each player needs their own copy of GTA IV for PC. Delirium supports versions 1.2.0.59 and 1.0.8.0. The installer prepares the solver inputs from the player's installation. The integration was developed against Delirium 0.9.3, revision `23aea85bc761c11b6d3798725ef42364e31ffeb4`. [Delirium upstream and requirements](https://github.com/PVCPC/delirium-physics/tree/23aea85bc761c11b6d3798725ef42364e31ffeb4)

## Checking the installation

Once in game, a `Delirium takeover` entry in `%LOCALAPPDATA%\SR2Delirium\host.log` identifies the character controlled by Delirium. `Applied Delirium pose` records the simulated transforms read back from SR2's collision bodies. `Applied Delirium render pose` records bone matrices written to the model and skinning palettes. The `ticks` counter measures SR2 simulation substeps for that ragdoll. The log also identifies characters that kept the native ragdoll and gives the reason.

## Building from source

Use Git, CMake, Rust with the `i686-pc-windows-msvc` target, and Visual Studio's x86 C++ desktop build tools. From a PowerShell session with CMake on PATH, run the following commands. Select the generator corresponding to your installed Visual Studio.

```powershell
rustup target add i686-pc-windows-msvc
.\engine\build-sdk.ps1
cmake -S . -B build/mod -A Win32
cmake --build build/mod --config Release --target SR2Delirium -- /m:1 /nr:false
.\packaging\New-Package.ps1
```

The ASI is written to `build/mod/Release/SR2Delirium.asi`. The packaging script creates and verifies a binary archive and its companion source archive under `dist`. Upstream license texts and dependency notices accompany the distribution. [Third-party components](packaging/ThirdParty.md)

## Verification

Development uses a private copy of the installed game with Juiced's portable save directory. The same scripted knockdowns run first on the stock solver and then with the ASI. The test compares game state, Delirium ownership, collision-body readback, and animation recovery for each character.

Two manual F10 presses in normal free roam showed how the starting motion affects balance. On a near-stationary press, the player's pelvis was `0.982 m` above the pavement at takeover and `0.964 m` above it 4.64 seconds later, with the balance task still active. On a moving press the player travelled `1.78 m` horizontally in the first 60 game substeps and eventually fell. SR2 released both ragdolls normally.

In single-player, the player and a store clerk each fell, recovered, and then fell and recovered together. The game also handled the clerk's death and removal. During the simultaneous knockdown, both characters' eleven collision bodies matched their Delirium targets on readback. Each model's 127 rendered bones also matched the requested positions to the precision of the game's floats. The largest reported orientation-axis error in that sample was below `0.000001`.

A separate native x86 test uses the real SR2 skeleton and locally prepared GTA IV data to exercise twelve concurrent Delirium actors, floor removal, and character-handle reuse. In a 14-NPC game test, SR2 admitted every NPC in turn, recycled three slots and kept eleven NPC ragdolls active. The player used the reserved twelfth slot, returned to standing and the mission removed all fourteen NPCs. The game tests used GTA IV `1.2.0.59`.

To repeat the native test after preparing your private data, run these commands from the source directory with the paths to your games.

```powershell
cmake --build build/mod --config Release --target verify_delirium
& .\build\mod\engine\Release\verify_delirium.exe 'D:\Games\GTAIV\GTAIV.exe' "$env:LOCALAPPDATA\SR2Delirium\data" 'D:\Games\Saints Row 2\meshes.vpp_pc'
```

In an open-water test the pelvis was about `0.9 m` above the water at the first simulated step. Delirium entered buoyancy as the player reached the wave surface and SR2 transitioned the player to swimming. The player then returned to dry land and completed another knockdown and recovery. Two separate helicopter drops started about `13.25 m` above water. The player entered Delirium's high-fall reaction during each descent and buoyancy on reaching the waves.

In a fixed-camera pistol test a standing NPC took `37.5` damage from one ordinary shot. Delirium started its gunshot task on the first substep of ownership, and SR2 subsequently returned the character to standing. A shot on a second NPC who was already down also started that task with the same single damage event.

An SUV hit a standing pedestrian in its path at `5.67 m/s`. The game put the pedestrian into a ragdoll on contact, and Delirium identified the same moving SUV. In another test an explosion changed a fallen clerk's limb velocity by `2.726 m/s` and the clerk got up afterward. A burning character entered Delirium's fire reaction. The player also died, respawned at a hospital more than a kilometre away, and completed another knockdown and recovery.

In a player-driven SUV test, the previous build approached a standing NPC at 12.9 m/s and slowed to 0.008 m/s within half a second of impact. With the vehicle contact fix, the SUV approached at 13.2 m/s and kept at least 14.4 m/s of forward speed during the same interval under acceleration. SR2 registered damage to the NPC and Delirium identified the SUV that struck them.

A separate test let the SUV coast through the impact with the player in the driver's seat and the accelerator released. All three runs struck the standing pedestrian at about 8.1 m/s. Half a second later, the SUV was moving at 5.46 m/s in stock SR2, 3.88 m/s in the previous mod and 5.58 m/s with the fix. Stock and fixed cars travelled 5.61 m and 5.80 m respectively in the first second. The fixed SUV also travelled 5.70 m in the first second after hitting a pedestrian who was already down.

A standing NPC took `8.4375` damage from a punch and started Delirium's melee task. A second hit on the same character during the ragdoll started a second reaction. A vehicle explosion started the blast task on the player.

A dead NPC remained on the same section of street across all 325 observations in the ground regression test. The pavement was at `−4.000 m` and the pelvis was at `−3.844 m` after 3,600 SR2 simulation substeps. A player ragdoll also traversed the On Track nightclub stairway and stayed in contact on the trailer park's wooden ramp. The standalone terrain test checks one-sided pavement, separate decks, an opening, and 1,800 fixed Delirium steps. [Terrain test commands](host/README.md#reproduce-the-road-support-regression)

A separate street test reproduced an NPC sinking and stretching. SR2 reported the same pavement to rays from above and below. The earlier build submitted both faces to Delirium, which could trap the limbs between them. In a replay of the captured fall, the deepest body part penetrated the pavement by 44.5 cm after landing. Giving Delirium the single supporting face reduced the maximum penetration over the same interval to 7 mm. In the game, the prone living NPC's 21 fitted collision shapes stayed within 3 mm of the street surface or above it during the sampled late poses.

In a single-player street test of the release build, a dead NPC stayed still when the player ran past 3.58 m away. A direct run into the same NPC moved it 67 cm. It returned to rest, reacted to a later step and was removed by the mission script. A living ragdoll also reacted to a walk and later returned to standing. In a separate recorded crossing, the player's right shoe struck a prone NPC's right thigh. Within half a second the NPC's foot had moved 18 cm, the deepest part of the body stayed within 8 mm of the pavement, and the model's bone lengths changed by less than 0.03 mm.

World contacts are reconstructed from local SR2 casts and oriented bounds for vehicles and other moving objects. Nearby geometry is sampled, so its detail depends on surface spacing and shape. Delirium reads wave and pool heights from the game's rigid-body water query. Co-op replication has not been verified.

REA 6.8.0 and Ghidra 12.1.4 were used on the executable above to verify the ragdoll pool, rigid-body motion change, simulation step, bone-transform lookup and collision query. Community function names and the Juiced source helped identify those paths. [SR2-Decomp physics research](https://github.com/16austin16/SR2-Decomp/blob/d849e7942ec022a95a050ce0b1c9dfbf04d32262/docs/analysis/53_physics_world_objects.md) · [Juiced source](https://github.com/kobraworksmodding/Saints-Row-2-Juiced-Patch)

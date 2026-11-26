# Delirium Physics for Saints Row 2

Delirium Physics brings active ragdolls to the Windows PC version of Saints Row 2. Players and NPCs try to keep their balance, brace for falls and react to punches, gunshots, explosions and moving vehicles. You can push a fallen NPC by walking into them, or press **F10** on foot to try balancing your own character. The integration has been tested in single-player with Saints Row 2: Juiced 9.3.2.

## Install on Windows

You need Windows 10 or 11, a supported Steam copy of Saints Row 2 and your own PC installation of **Grand Theft Auto IV**, version **1.2.0.59** or **1.0.8.0**. The first installation needs internet access to download Delirium's character-data exporter (about 159 MiB).

1. Close Saints Row 2, download **SR2Delirium-Setup.exe**, and open it. [Download the Windows installer](https://github.com/breadkd/sr2-delirium-physics/releases/latest/download/SR2Delirium-Setup.exe)
2. Check the two game folders. Setup looks in your Steam libraries. If a field is empty or points to the wrong copy, click **Browse** and select `SR2_pc.exe` or `GTAIV.exe`.
3. Click **Install** and wait for **Installed**. Setup handles the x86 Visual C++ runtime, ASI loader and GTA IV data. Windows may ask for permission to install a prerequisite or write to your game folder.
4. Launch Saints Row 2, load a single-player save and press **F10** on foot to try balancing your character.

To update an installer-managed copy, open the latest installer and click **Update / repair**. To uninstall, close the game, open setup and click **Remove**. Your existing ASI loader, edited settings and private GTA IV exports are preserved. The portable ZIP is also available. [Full installation and removal guide](packaging/Install.md)

## How ragdolls work

At takeover the mod fits Delirium's 21 body parts to the character's current animated pose, transfers the limb velocities, and gives the solver control of the model and the game's eleven collision bodies. Active characters share a 60 Hz physics clock. SR2 still decides health, weapon damage, death, recovery animations and despawning. The player keeps normal on-foot controls until SR2 puts them into a ragdoll.

When an NPC survives a gunshot, Delirium tracks the wound as the struck limb moves. A leg shot makes the NPC give way and reach down to hold the injured leg. The reach uses the palm position from the NPC's own model. To see it in free roam, fire a single pistol round into a standing NPC's thigh or calf and give them time to react.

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

For a surviving NPC, `Delirium gunshot reaction` records the hit region and the hand reaching for the wound. During a longer hold, `Delirium wound hold` records the distance in metres from that palm to the moving mark at one and two seconds of simulation.

## Building from source

Use Git, CMake, Rust with the `i686-pc-windows-msvc` target, and Visual Studio's x86 C++ desktop build tools. From a PowerShell session with CMake on PATH, run the following commands. Select the generator corresponding to your installed Visual Studio.

```powershell
rustup target add i686-pc-windows-msvc
.\engine\build-sdk.ps1
cmake -S . -B build/mod -A Win32
cmake --build build/mod --config Release --target SR2Delirium -- /m:1 /nr:false
.\packaging\New-Package.ps1
```

The ASI is written to `build/mod/Release/SR2Delirium.asi`. On Windows, the packaging script uses the .NET Framework 4.x C# compiler to build `dist/SR2Delirium-Setup.exe`. It also creates the portable and source ZIPs and verifies that the EXE embeds the same portable package. Upstream license texts and dependency notices accompany the distribution. [Third-party components](packaging/ThirdParty.md)

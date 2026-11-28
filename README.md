# Delirium Physics for Saints Row 2

Delirium Physics brings active ragdolls to the Windows PC version of Saints Row 2. Players and NPCs try to keep their balance, brace for falls and react to punches, gunshots, explosions and moving vehicles. Run into a pedestrian to make them stumble, walk into a fallen NPC to push them, or press **F10** on foot to try balancing your own character. The integration has been tested in single-player with Saints Row 2: Juiced 9.3.2.

## Install v0.8.0 on Windows

> [!WARNING]
> Microsoft Defender quarantined the v0.6.0 installer as `Trojan:Script/Wacatac.H!ml`. If your antivirus blocks setup, the release also includes a portable ZIP. [Portable installation guide](packaging/Install.md)

**Juiced Patch is required.** You need Windows 10 or 11, Saints Row 2 for PC with the final 1.2 physics build, and your own PC installation of **Grand Theft Auto IV**, version **1.2.0.59** or **1.0.8.0**. Setup can install Juiced for you. The first installation downloads Delirium's character-data exporter (about 159 MiB).

1. Close Saints Row 2, download **SR2Delirium-Setup.exe**, and open it. [Download the Windows installer](https://github.com/breadkd/sr2-delirium-physics/releases/latest/download/SR2Delirium-Setup.exe)
2. Check the two game folders. Setup searches Steam libraries and registered GOG installations. For a disc installation, a custom folder or a second copy, click **Browse** and select your own `SR2_pc.exe` or `GTAIV.exe`.
3. Choose **Install with Juiced** to get the official Juiced Patch 9.3.2 (39 MiB) and Delirium together. If you already have Juiced, choose **Use installed Juiced** or **Update / repair**. Setup checks for the patch and handles the x86 Visual C++ runtime, ASI loader and GTA IV data.
4. Launch Saints Row 2. If Juiced offers its first-run update on an original Steam installation, follow that prompt, then launch the game again through Steam. Load a single-player save and press **F10** on foot to try balancing your character.

To update an installer-managed copy, open the latest installer and click **Update / repair**. To uninstall, close the game, open setup and click **Remove**. Your existing ASI loader, edited settings and private GTA IV exports are preserved. The portable ZIP is also available. [Full installation and removal guide](packaging/Install.md)

## How ragdolls work

At takeover the mod fits Delirium's 21 body parts to the character's current animated pose, transfers the limb velocities, and gives the solver control of the model and the game's eleven collision bodies. Active characters share a 60 Hz physics clock. SR2 handles health, weapon damage, death and despawning. The player keeps normal on-foot controls until SR2 puts them into a ragdoll.

If a surviving NPC catches their balance, they can go straight back to walking. On the ground, Delirium uses SR2's face-up or face-down motion to guide the NPC's muscles. Their body stays under physics control as they rise, and SR2 takes over walking once they can stand on their own.

When an NPC survives a gunshot, Delirium tracks the wound as the struck limb moves. An NPC who is already running can take recovery steps and reach for the wound while slowing down. A leg shot can make the NPC give way and reach down to hold the injured leg. The reach uses the palm position from the NPC's own model. To see it in free roam, fire a single pistol round into a standing NPC's thigh or calf and give them time to react.

An NPC already fighting you can keep a drawn pistol, SMG, rifle or shotgun during a knockdown. The free hand reaches for the wound while the gun hand tracks you. They can fire from the ground once they can see you and line up the barrel. They use the same weapon and magazine. Semiautomatic pistols fire spaced single shots. The AK usually fires two or three rounds, then pauses about a second or two to aim again. Taking cover or losing sight of you can cut a burst short. Each shot kicks the gun arm back. An AK burst lifts the barrel more than a pistol shot, and a moving arm gives shots more spread.

If the free hand itself is hurt, they draw it toward their chest. For a hit squarely in the middle of the back, they reach toward the shoulder on the free-hand side. The hand can stay in front of that shoulder, especially while the other arm is holding up a rifle.

Taser hits make the player and NPCs jolt as they try to keep their balance. Their legs gradually give way and they fall to the floor. A short hit can leave a brief tremor as their knees buckle.

When a car hits a standing pedestrian, SR2 handles the initial impact and damage. Once Delirium takes over, the moving car pushes the pedestrian through Delirium's solver. A surviving pedestrian squeezed upright against a wall can brace both palms on the hood and release them as the car backs away. SR2's chassis and suspension ignore the rigid bodies that mirror the Delirium pose, so the wheels can reach the pavement beneath the pedestrian.

If someone tries to pull you out of the driver's seat, accelerate as they reach the door handle. Delirium briefly remembers the reach if the entry animation drops out as the car begins to move. The NPC can catch the handle with both hands and be dragged alongside the car until they let go. If you stay parked, the carjacking plays out normally. You can try this in a taxi or an SUV without a special key.

Walk or run into a standing pedestrian to start a Delirium balance reaction. A slow bump jostles them. A direct sprint pushes their whole body in the direction of impact while the shoulder or arm you hit reacts locally. Their footing determines whether they catch themselves or fall. Step clear and run back into them to try another hit.

Walking into a ragdolled NPC pushes the body through the player's collision shape, animated shoes and shins. Dead NPCs can settle and wake again on contact while they occupy one of SR2's ragdoll slots. SR2 can reclaim those slots as more characters fall. The character model and its collision bodies share an interpolated pose between Delirium's physics updates.

## Ragdoll on command

Press **F10** while on foot to give Delirium control of your character for about six seconds. On the ground, your character tries to keep their feet and carries their existing speed into the simulation. Try it while walking or running to see them adjust their stance. In midair they brace for the fall. Release F10 before pressing it again.

After a knockdown, the player and NPCs use Saints Row 2’s original get-up animation. It starts once the game allows recovery and the body has settled on the ground. A fresh impact or a continuing roll delays it. Characters who catch their balance can go straight back to walking.

To change the binding, edit `RagdollKey` under `[Delirium]` in the game's `SR2Delirium.ini` and restart SR2. The default is `121` for F10. Use `0` to turn the shortcut off. [Windows virtual-key codes](https://learn.microsoft.com/en-us/windows/win32/inputdev/virtual-key-codes)

## Compatibility

Setup recognizes the original Steam build 1076239 and compatible PC 1.2 executables by their game code. The mod also checks the physics and character-pose routines at startup. GOG and updated DVD copies can be selected in setup. Delirium gameplay testing to date covers Steam. The German low-violence executable and older game versions are outside the supported builds. [Juiced's PC compatibility notes](https://github.com/kobraworksmodding/Saints-Row-2-Juiced-Patch/wiki/FAQ)

Delirium activates only when Juiced is loaded. On original Steam installations it also waits for Juiced's first-run update. Setup downloads the patch directly from Kobraworks and checks its SHA-256. Removing Delirium keeps Juiced available for your other mods. [Official Juiced Patch 9.3.2 release](https://github.com/kobraworksmodding/Saints-Row-2-Juiced-Patch/releases/tag/v9.3.2)

Each player needs their own copy of GTA IV for PC. Delirium supports versions 1.2.0.59 and 1.0.8.0. The installer prepares the solver inputs from the player's installation. The integration was developed against Delirium 0.9.3, revision `23aea85bc761c11b6d3798725ef42364e31ffeb4`. [Delirium upstream and requirements](https://github.com/PVCPC/delirium-physics/tree/23aea85bc761c11b6d3798725ef42364e31ffeb4)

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

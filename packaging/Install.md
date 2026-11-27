# Saints Row 2 Delirium installation

### Windows installer

1. Install the final PC 1.2 version of Saints Row 2 and your own GTA IV for PC, version **1.2.0.59** or **1.0.8.0**. **Juiced Patch is required** and can be installed in step 3. Close Saints Row 2 before running setup.
2. Open **SR2Delirium-Setup.exe** on Windows 10 or 11. Check the detected game folders, or click **Browse** to select the corresponding game executable. [Download the Windows installer](https://github.com/breadkd/sr2-delirium-physics/releases/latest/download/SR2Delirium-Setup.exe)
3. Choose **Install with Juiced** for Delirium and the official Juiced Patch 9.3.2. If Juiced is already installed, choose **Use installed Juiced** or **Update / repair**. Setup checks the patch and x86 Visual C++ runtime, prepares your GTA IV data and adds the verified ASI loader if needed. The first character-data download is about 159 MiB. Juiced adds 39 MiB.
4. Once setup reports **Installed**, start SR2. On an original Steam copy, Juiced can show its own first-run update and Windows permission prompt. After the update finishes, start the game again through Steam. Press **F10** on foot in single-player.

To upgrade an installer-managed copy, open the new EXE and choose **Update / repair**. Choose **Remove** to uninstall recorded mod files. Edited settings, pre-existing loaders and private character data are preserved. If you previously copied the mod files by hand, setup will identify any conflicting file by name. Back up the old mod files before moving those files out of the game folder and retrying.

### Portable ZIP

Extract the binary ZIP to its own folder and open PowerShell there. Close Saints Row 2 before installing or removing the mod.

To update an installer-managed copy, run `Manage-Mod.ps1` from the new ZIP with the same game directory. For a manual update, replace both `scripts\SR2Delirium.asi` and `delirium_physics.dll` from the same ZIP. The door grip and wound reactions use functions in the matching physics DLL.

The Windows x86 build uses Microsoft's Visual C++ v14 runtime. Install the current **x86** redistributable if Windows reports a missing `MSVCP140` or `VCRUNTIME140` DLL. [Microsoft's supported Visual C++ downloads](https://learn.microsoft.com/en-us/cpp/windows/latest-supported-vc-redist)

```powershell
.\Manage-Mod.ps1 -GameDir 'C:\Program Files (x86)\Steam\steamapps\common\Saints Row 2' -InstallLoader -IncludeJuiced
```

If Windows PowerShell reports that scripts are disabled, use the command below to run this installer with the `RemoteSigned` policy for one process. For a downloaded release you trust, open the ZIP's Properties and select **Unblock** if Windows offers it, then extract the ZIP. [PowerShell execution policies](https://learn.microsoft.com/en-us/powershell/module/microsoft.powershell.core/about/about_execution_policies)

```powershell
powershell.exe -NoProfile -ExecutionPolicy RemoteSigned -File .\Manage-Mod.ps1 -GameDir 'C:\Program Files (x86)\Steam\steamapps\common\Saints Row 2' -InstallLoader -IncludeJuiced
```

Select the directory containing `SR2_pc.exe`. Setup recognizes the original Steam executable and checks the game code of other PC 1.2 builds, including copies installed elsewhere. Run `.\sr2_verify_build.exe "D:\Games\Saints Row 2\SR2_pc.exe"` to check a copy before installing. Delirium gameplay testing to date covers Steam.

Use `-IncludeJuiced` to download and install the required patch, or use `-JuicedArchive "D:\Downloads\SR2_JUICED.zip"` for a previously downloaded official 9.3.2 ZIP. Omit both switches to use an existing Juiced installation. The same checksum applies to either download route. Setup preserves existing Juiced settings. When setup replaces the original `DFEngine.dll`, its backup is stored at `SR2Delirium-Backups\Juiced\DFEngine.dll` inside the game folder. Removing Delirium leaves Juiced installed. [Juiced release and documentation](https://github.com/kobraworksmodding/Saints-Row-2-Juiced-Patch/releases/tag/v9.3.2)

Omit `-InstallLoader` if your setup already loads ASI mods. For offline loader installation, pass `-LoaderArchive C:\path\to\Ultimate-ASI-Loader-NoPDB.zip`. The installer verifies the archive and DLL before adding a new loader.

Setup looks for GTA IV beside the Saints Row 2 Steam directory at `Grand Theft Auto IV\GTAIV`. Use `-GtaIV 'D:\Games\GTAIV'` for another installation. Each player needs their own supported GTA IV PC copy, version 1.2.0.59 or 1.0.8.0. The installer runs Delirium's official exporter if private files are missing. The first export downloads about 159 MiB. Use `-Data 'D:\My private data\Delirium'` to select another private export directory. The default is `%LOCALAPPDATA%\SR2Delirium\data`.

At startup, the mod reads the Playroom's firearm reaction speeds from `common\data\WeaponInfo.xml` in your base GTA IV installation. If the file is missing, it uses the Playroom's built-in fallback speed.

Press **F10** while on foot to put your character under Delirium's active balance. You can try it from a standstill or while moving. The character tries to keep their footing, and SR2 handles getting up after a fall. Release the key before pressing it again.

To change the button, set `RagdollKey` in the `[Delirium]` section of `SR2Delirium.ini` to the decimal Windows virtual-key code and restart SR2. F10 is `121`. Set `0` to disable the button. [Windows virtual-key codes](https://learn.microsoft.com/en-us/windows/win32/inputdev/virtual-key-codes)

The mod uses `scripts\SR2Delirium.asi`, `delirium_physics.dll` and `SR2Delirium.ini` in the game installation. Runtime messages are written to `%LOCALAPPDATA%\SR2Delirium\host.log`.

### Manual installation

Install Juiced Patch first and complete its first launch. Delirium checks the loaded patch before registering its physics callbacks. [Juiced Patch 9.3.2](https://github.com/kobraworksmodding/Saints-Row-2-Juiced-Patch/releases/tag/v9.3.2)

Copy `scripts\SR2Delirium.asi` to the game's `scripts` folder and `delirium_physics.dll` beside `SR2_pc.exe`. Use an existing ASI loader or add the verified 32-bit `dinput8.dll` described in `ThirdParty.md`. Extract the official Delirium v0.9.3 Windows Playroom ZIP to its own folder. Run its executable once with your GTA IV directory to prepare the private data.

```powershell
.\delirium-room.exe --game 'D:\Games\GTAIV' --export "$env:LOCALAPPDATA\SR2Delirium\data"
```

For a nonstandard GTA IV or data location, create `SR2Delirium.ini` beside `SR2_pc.exe` and adjust these paths.

```ini
[Delirium]
GTAIV=D:\Games\GTAIV
Data=D:\My private data\Delirium
RagdollKey=121
```

After a manual installation, remove the two mod binaries to uninstall. Also remove any configuration or loader you added exclusively for this mod.

### Installer removal

Run the following from the extracted package to uninstall.

```powershell
.\Manage-Mod.ps1 -GameDir 'C:\Program Files (x86)\Steam\steamapps\common\Saints Row 2' -Uninstall
```

The installer records files it adds. Removal checks their current hashes and preserves edited files, existing loaders, and the player's private exports. The companion source ZIP includes the mod's source and build scripts. Delirium's exact source revision and the loader and exporter downloads are listed in `ThirdParty.md`.

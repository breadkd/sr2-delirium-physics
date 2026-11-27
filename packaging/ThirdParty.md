# Third-party software

The Saints Row 2 integration is licensed under the GNU General Public License version 3 only. Its license is in `LICENSE`. The companion `SR2Delirium-Source.zip` contains the integration source and build scripts.

The Windows x86 physics DLL is built from Delirium Physics 0.9.3, commit `23aea85bc761c11b6d3798725ef42364e31ffeb4`. Its license is GPL version 3 only with an additional permission for certain Unreal Engine combinations. The original terms are preserved in `LICENSE-Delirium`. The build script obtains this revision and uses its Cargo.lock. The binary package includes the Rust dependency notices in `Delirium-Notices.zip`. [Exact Delirium source](https://github.com/PVCPC/delirium-physics/tree/23aea85bc761c11b6d3798725ef42364e31ffeb4) · [Source archive](https://github.com/PVCPC/delirium-physics/archive/23aea85bc761c11b6d3798725ef42364e31ffeb4.tar.gz)

Each player runs Delirium's official exporter against their own GTA IV PC installation. Its character and tuning files belong in the player's private data directory. The exporter used here is v0.9.3, Windows ZIP SHA-256 `59d5904619e8bb1994c36bb853fa0742d3a3e21f895e9157363103a5a29e9ffd`. [Official release](https://github.com/PVCPC/delirium-physics/releases/tag/v0.9.3)

The x86 build applies `engine/sr2-sdk.patch` from the companion source ZIP. It exposes the fitted collision-shape transforms and preserves rest timers when the game polls vehicles or water. Motionless neighbouring bodies can settle and wake on a new contact. When SR2 rebuilds a terrain mesh, the solver checks each cached contact against the replacement surface. A change larger than 0.5 mm at the contact or the loss of that support releases the old contact. The changes carry the Delirium license.

The patch also adds an optional wound hold to Delirium's shot response. The SR2 integration supplies the point on the struck body part and the palm centres from the character model. Delirium applies the reach through its articulated body and collision solver.

The door grab uses Delirium's Playroom taxi-grab task. SR2 supplies the animated handle and the two palms from the character model. The SDK patch lets the hands and forearms reach that handle inside SR2's simplified vehicle collision box. The integration adjusts the skinned elbows and shoulders to meet the two grip points while preserving the character's arm lengths.

The optional Ultimate ASI Loader is downloaded separately from ThirteenAG's v10.0.5 release. Select the 32-bit `Ultimate-ASI-Loader-NoPDB.zip`. Its archive SHA-256 is `2e53d6029936f0bb8bebbdd456ed7038e8f741ec2725e126ed4c9ad0dd31d96a`. Its `dinput8.dll` SHA-256 is `9223bc8eb76e7a5c896806fbfb0433b1a29a36123c8d3034e76a820ceb858780`. Place it beside `SR2_pc.exe` when the game needs an ASI loader. The installer reuses any existing file at that path. [Official loader release and source](https://github.com/ThirteenAG/Ultimate-ASI-Loader/releases/tag/v10.0.5)

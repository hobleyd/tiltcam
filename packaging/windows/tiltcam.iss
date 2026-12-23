; Inno Setup script for the TiltCAM Windows installer. Built by CI with:
;   iscc /DMyAppVersion=<version> packaging\windows\tiltcam.iss
#ifndef MyAppVersion
  #define MyAppVersion "0.0.0"
#endif

[Setup]
AppId={{6E0C3B7A-5D2F-4C1E-9A8B-7F3D2E1C0B9A}
AppName=TiltCAM
AppVersion={#MyAppVersion}
AppPublisher=TiltCAM
DefaultDirName={autopf}\TiltCAM
DefaultGroupName=TiltCAM
DisableProgramGroupPage=yes
PrivilegesRequiredOverridesAllowed=dialog
OutputDir=..\..\dist
OutputBaseFilename=tiltcam-{#MyAppVersion}
Compression=lzma2
SolidCompression=yes
ArchitecturesAllowed=x64compatible
ArchitecturesInstallIn64BitMode=x64compatible
WizardStyle=modern
CloseApplications=yes
RestartApplications=no

[Files]
Source: "..\..\target\release\tiltcam.exe"; DestDir: "{app}"; Flags: ignoreversion
Source: "..\..\target\release\tiltcam-cli.exe"; DestDir: "{app}"; Flags: ignoreversion
Source: "..\..\machines\*"; DestDir: "{app}\machines"; Flags: ignoreversion
Source: "..\..\examples\demo_project.toml"; DestDir: "{app}\examples"; Flags: ignoreversion
Source: "..\..\README.md"; DestDir: "{app}"; Flags: ignoreversion

[Icons]
Name: "{group}\TiltCAM"; Filename: "{app}\tiltcam.exe"
Name: "{autodesktop}\TiltCAM"; Filename: "{app}\tiltcam.exe"; Tasks: desktopicon

[Tasks]
Name: "desktopicon"; Description: "Create a desktop shortcut"; Flags: unchecked

[Run]
Filename: "{app}\tiltcam.exe"; Description: "Launch TiltCAM"; Flags: nowait postinstall skipifsilent
; A silent install is the in-app updater: start the new version once it's in place.
Filename: "{app}\tiltcam.exe"; Flags: nowait runasoriginaluser; Check: WizardSilent

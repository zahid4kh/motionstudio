; MotionStudio installer for Windows (Inno Setup 6). Build it from a staged program folder:
;
;   cmake --install build --component MotionStudio --prefix windows\stage
;   windeployqt (see README › Windows packages), then
;   iscc /DAppVersion=0.2.0 /DSourceDir=<stage> /DOutputDir=windows\dist windows\MotionStudio.iss
;
; Optional: /DOcctDir=<folder with bin\ holding the DLLs of cmake\occt-runtime.txt> /DOcctSizeMB=61
; adds the task "STEP import support", which installs OpenCASCADE into {app}\occt (offline
; installs). Without it the app offers the download the first time STEP import is used.
;
; - Per user by default, no admin rights: %LOCALAPPDATA%\Programs\MotionStudio. Everything it
;   needs is inside that folder (Qt, MuJoCo, the MSVC runtime, app-local).
; - An installed MotionStudio is uninstalled first (silently, keeping the user's files), so no
;   file of the old version stays in the program folder.
; - .mstudio files open with MotionStudio; .step/.stp get "Open with MotionStudio".
; - Uninstall removes the program, its shortcuts and its file types. The user's settings and the
;   components MotionStudio downloaded (OpenCASCADE) are kept unless the user says to delete
;   them; a silent uninstall keeps them. Projects are the user's files and are never touched.

#ifndef AppVersion
  #error Pass /DAppVersion=x.y.z (the version in CMakeLists.txt's project())
#endif
#ifndef SourceDir
  #error Pass /DSourceDir=<staged program folder>
#endif
#ifndef OutputDir
  #define OutputDir "."
#endif
#ifndef OcctSizeMB
  #define OcctSizeMB "61"
#endif
#define AppGuid "{A522E4B1-1C66-4549-80BA-C3E502A9805D}"
; SetCurrentProcessExplicitAppUserModelID in src/main.cpp: the Start menu shortcut carries the
; same id, so the taskbar groups the running app with its pinned shortcut
#define AppUserModelId "MotionStudio.MotionStudio"

[Setup]
AppId={{A522E4B1-1C66-4549-80BA-C3E502A9805D}
AppName=MotionStudio
AppVersion={#AppVersion}
AppVerName=MotionStudio {#AppVersion}
AppPublisher=MotionStudio
AppCopyright=Copyright (c) 2026 Zahid Khalilov, MIT License
AppPublisherURL=https://github.com/zahid4kh/motionstudio
VersionInfoVersion={#AppVersion}
VersionInfoProductName=MotionStudio
VersionInfoDescription=MotionStudio {#AppVersion} installer
DefaultDirName={autopf}\MotionStudio
DisableProgramGroupPage=yes
PrivilegesRequired=lowest
PrivilegesRequiredOverridesAllowed=dialog
ArchitecturesAllowed=x64compatible
ArchitecturesInstallIn64BitMode=x64compatible
MinVersion=10.0.17763
OutputDir={#OutputDir}
OutputBaseFilename=MotionStudio-{#AppVersion}-setup
SetupIconFile=..\resources\windows\MotionStudio.ico
UninstallDisplayIcon={app}\MotionStudio.exe
UninstallDisplayName=MotionStudio
WizardStyle=modern
Compression=lzma2/max
SolidCompression=yes
CloseApplications=yes
RestartApplications=no
ChangesAssociations=yes
UsePreviousTasks=yes

[Tasks]
Name: "desktopicon"; Description: "Create a desktop shortcut"; GroupDescription: "Shortcuts:"; Flags: unchecked
#ifdef OcctDir
Name: "occt"; Description: "STEP import support (OpenCASCADE, {#OcctSizeMB} MB); without it, MotionStudio offers the download when it is needed"; GroupDescription: "Optional:"
#endif

[Files]
Source: "{#SourceDir}\*"; DestDir: "{app}"; Flags: ignoreversion recursesubdirs createallsubdirs
#ifdef OcctDir
Source: "{#OcctDir}\*"; DestDir: "{app}\occt"; Flags: ignoreversion recursesubdirs createallsubdirs; Tasks: occt
#endif

[Icons]
Name: "{autoprograms}\MotionStudio"; Filename: "{app}\MotionStudio.exe"; AppUserModelID: "{#AppUserModelId}"; Comment: "Build, automate and simulate machines"
Name: "{autodesktop}\MotionStudio"; Filename: "{app}\MotionStudio.exe"; AppUserModelID: "{#AppUserModelId}"; Comment: "Build, automate and simulate machines"; Tasks: desktopicon

[Registry]
; HKA = HKCU for a per-user install, HKLM for all users
Root: HKA; Subkey: "Software\Classes\.mstudio"; ValueType: string; ValueName: ""; ValueData: "MotionStudio.Project"; Flags: uninsdeletevalue
Root: HKA; Subkey: "Software\Classes\.mstudio"; ValueType: string; ValueName: "Content Type"; ValueData: "application/x-motionstudio-project"; Flags: uninsdeletevalue
Root: HKA; Subkey: "Software\Classes\.mstudio\OpenWithProgids"; ValueType: string; ValueName: "MotionStudio.Project"; ValueData: ""; Flags: uninsdeletevalue
Root: HKA; Subkey: "Software\Classes\MotionStudio.Project"; ValueType: string; ValueName: ""; ValueData: "MotionStudio Project"; Flags: uninsdeletekey
Root: HKA; Subkey: "Software\Classes\MotionStudio.Project\DefaultIcon"; ValueType: string; ValueName: ""; ValueData: """{app}\MotionStudio.exe"",0"
Root: HKA; Subkey: "Software\Classes\MotionStudio.Project\shell\open\command"; ValueType: string; ValueName: ""; ValueData: """{app}\MotionStudio.exe"" ""%1"""
; STEP: offered under "Open with", never taken over from the user's CAD system
Root: HKA; Subkey: "Software\Classes\MotionStudio.Step"; ValueType: string; ValueName: ""; ValueData: "STEP model (import into MotionStudio)"; Flags: uninsdeletekey
Root: HKA; Subkey: "Software\Classes\MotionStudio.Step\DefaultIcon"; ValueType: string; ValueName: ""; ValueData: """{app}\MotionStudio.exe"",0"
Root: HKA; Subkey: "Software\Classes\MotionStudio.Step\shell\open\command"; ValueType: string; ValueName: ""; ValueData: """{app}\MotionStudio.exe"" ""%1"""
Root: HKA; Subkey: "Software\Classes\.step\OpenWithProgids"; ValueType: string; ValueName: "MotionStudio.Step"; ValueData: ""; Flags: uninsdeletevalue
Root: HKA; Subkey: "Software\Classes\.stp\OpenWithProgids"; ValueType: string; ValueName: "MotionStudio.Step"; ValueData: ""; Flags: uninsdeletevalue
Root: HKA; Subkey: "Software\Classes\Applications\MotionStudio.exe"; ValueType: string; ValueName: "FriendlyAppName"; ValueData: "MotionStudio"; Flags: uninsdeletekey
Root: HKA; Subkey: "Software\Classes\Applications\MotionStudio.exe\SupportedTypes"; ValueType: string; ValueName: ".mstudio"; ValueData: ""
Root: HKA; Subkey: "Software\Classes\Applications\MotionStudio.exe\SupportedTypes"; ValueType: string; ValueName: ".step"; ValueData: ""
Root: HKA; Subkey: "Software\Classes\Applications\MotionStudio.exe\SupportedTypes"; ValueType: string; ValueName: ".stp"; ValueData: ""

[Run]
Filename: "{app}\MotionStudio.exe"; Description: "Start MotionStudio"; Flags: nowait postinstall skipifsilent

[Code]
const
  UninstallSubkey = 'Software\Microsoft\Windows\CurrentVersion\Uninstall\{#AppGuid}_is1';

function UninstallRoot: Integer;
begin
  if IsAdminInstallMode then Result := HKLM else Result := HKCU;
end;

// The installed version is removed first, keeping the user's files (a silent uninstall keeps
// them), so no file of the old version stays behind.
function PrepareToInstall(var NeedsRestart: Boolean): String;
var
  Uninstaller: String;
  Code, I: Integer;
begin
  Result := '';
  if not RegQueryStringValue(UninstallRoot, UninstallSubkey, 'UninstallString', Uninstaller) then
    Exit;
  Uninstaller := RemoveQuotes(Uninstaller);
  if not FileExists(Uninstaller) then
    Exit;
  Log('Removing the installed version first: ' + Uninstaller);
  if not Exec(Uninstaller, '/VERYSILENT /SUPPRESSMSGBOXES /NORESTART', '', SW_HIDE, ewWaitUntilTerminated, Code) then begin
    Result := 'The installed MotionStudio could not be removed first: ' + SysErrorMessage(Code);
    Exit;
  end;
  // The uninstaller finishes in a copy of itself: wait (at most 60 s) until it is gone
  for I := 1 to 240 do begin
    if not RegKeyExists(UninstallRoot, UninstallSubkey) and not FileExists(Uninstaller) then
      Break;
    Sleep(250);
  end;
  if RegKeyExists(UninstallRoot, UninstallSubkey) then
    Result := 'The installed MotionStudio could not be removed first. Uninstall it in Settings > Apps, then run this installer again.';
end;

// Settings (HKCU\Software\MotionStudio) and downloaded components (%LOCALAPPDATA%\MotionStudio:
// OpenCASCADE, caches) are kept unless the user says otherwise; a silent uninstall keeps them.
procedure RemoveUserData;
var
  Local: String;
begin
  Local := ExpandConstant('{localappdata}\MotionStudio');
  if UninstallSilent then
    Exit;
  if not DirExists(Local) and not RegKeyExists(HKCU, 'Software\MotionStudio') then
    Exit;
  if MsgBox('Also delete MotionStudio''s settings and the components it downloaded?' + #13#10#13#10 +
            '    ' + Local + '   (OpenCASCADE for STEP import, caches)' + #13#10 +
            '    HKEY_CURRENT_USER\Software\MotionStudio   (settings)' + #13#10#13#10 +
            'Your projects are not touched either way. Keep these if you will install MotionStudio again.',
            mbConfirmation, MB_YESNO or MB_DEFBUTTON2) <> IDYES then
    Exit;
  if DirExists(Local) and not DelTree(Local, True, True, True) then
    MsgBox('Could not delete ' + Local + '. Delete it yourself.', mbError, MB_OK);
  RegDeleteKeyIncludingSubkeys(HKCU, 'Software\MotionStudio');
end;

procedure CurUninstallStepChanged(CurUninstallStep: TUninstallStep);
begin
  if CurUninstallStep = usPostUninstall then
    RemoveUserData;
end;

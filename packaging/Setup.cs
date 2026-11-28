using System;
using System.Collections.Generic;
using System.ComponentModel;
using System.Diagnostics;
using System.Drawing;
using System.IO;
using System.IO.Compression;
using System.Linq;
using System.Reflection;
using System.Security.Principal;
using System.Text;
using System.Windows.Forms;

[assembly: AssemblyTitle("Delirium Physics for Saints Row 2")]
[assembly: AssemblyProduct("Delirium Physics for Saints Row 2")]
[assembly: AssemblyDescription("Windows installer for the Saints Row 2 single-player mod")]
[assembly: AssemblyVersion("0.8.0.0")]
[assembly: AssemblyFileVersion("0.8.0.0")]

namespace SR2Delirium.Setup
{
    internal static class Installer
    {
        internal const string Receipt = "SR2Delirium.install.json";
        internal const string Done = "Installed. Start Saints Row 2 and press F10 on foot to try Delirium.";
        internal const string JuicedDone = "Installed with Juiced. On your first Steam launch, follow Juiced's setup prompt, then launch the game again. Try F10 on foot.";
        internal const string Removed = "Removal complete. Your GTA IV character data is still available.";
        private static readonly string[] Files = { "Manage-Mod.ps1", "Install-Juiced.ps1", "sr2_verify_build.exe", "prepare-data.ps1", "delirium_physics.dll", "scripts/SR2Delirium.asi" };

        private static string Arguments(IEnumerable<string> args)
        {
            // Paths can contain spaces. Double trailing backslashes before the closing quote.
            return String.Join(" ", args.Select(delegate(string s) {
                if (s.IndexOf('"') >= 0) throw new ArgumentException("A path contains a quotation mark.");
                string trimmed = s.TrimEnd('\\');
                return "\"" + s + new string('\\', s.Length - trimmed.Length) + "\"";
            }));
        }

        private static string Extract(bool privileged)
        {
            // Extract again inside an administrator-owned folder when applying to a protected game.
            string parent = privileged ? Environment.GetFolderPath(Environment.SpecialFolder.ProgramFiles) : Path.GetTempPath();
            string folder = Path.Combine(parent, "SR2Delirium-Setup-" + Guid.NewGuid().ToString("N"));
            Directory.CreateDirectory(folder);
            try
            {
                Directory.CreateDirectory(Path.Combine(folder, "scripts"));
                Assembly self = typeof(Installer).Assembly;
                using (Stream payload = self.GetManifestResourceStream("SR2Delirium.Package.zip"))
                using (var zip = new ZipArchive(payload, ZipArchiveMode.Read))
                {
                    foreach (string name in Files)
                    {
                        ZipArchiveEntry item = zip.GetEntry(name);
                        if (item == null || item.Length == 0) throw new InvalidDataException("The installer package is incomplete.");
                        using (Stream src = item.Open())
                        using (FileStream dst = new FileStream(Path.Combine(folder, name), FileMode.CreateNew, FileAccess.Write))
                            src.CopyTo(dst);
                    }
                }
                using (Stream src = self.GetManifestResourceStream("SR2Delirium.Prepare.ps1"))
                using (FileStream dst = new FileStream(Path.Combine(folder, "Setup-Prepare.ps1"), FileMode.CreateNew, FileAccess.Write))
                    src.CopyTo(dst);
                return folder;
            }
            catch { Clean(folder); throw; }
        }

        private static void Clean(string folder)
        {
            foreach (string name in Files.Concat(new[] { "Setup-Prepare.ps1", "vc_redist.x86.exe" }))
                File.Delete(Path.Combine(folder, name));
            string scripts = Path.Combine(folder, "scripts");
            if (Directory.Exists(scripts)) Directory.Delete(scripts);
            Directory.Delete(folder);
        }

        private static void Script(string folder, string script, List<string> arguments, Action<string> report)
        {
            var args = new List<string> { "-NoLogo", "-NoProfile", "-NonInteractive", "-ExecutionPolicy", "RemoteSigned", "-File", Path.Combine(folder, script) };
            args.AddRange(arguments);
            var info = new ProcessStartInfo(Path.Combine(Environment.SystemDirectory, @"WindowsPowerShell\v1.0\powershell.exe"), Arguments(args));
            info.WorkingDirectory = folder;
            info.UseShellExecute = false;
            // Windows PowerShell must discover its own modules when setup was launched from PowerShell 7.
            info.EnvironmentVariables.Remove("PSModulePath");
            info.CreateNoWindow = true;
            info.RedirectStandardError = true;
            info.RedirectStandardOutput = true;
            var errors = new StringBuilder();
            using (var child = new Process { StartInfo = info })
            {
                child.OutputDataReceived += delegate(object sender, DataReceivedEventArgs e) {
                    if (!String.IsNullOrWhiteSpace(e.Data)) report(e.Data);
                };
                child.ErrorDataReceived += delegate(object sender, DataReceivedEventArgs e) {
                    if (!String.IsNullOrWhiteSpace(e.Data)) { errors.AppendLine(e.Data); report(e.Data); }
                };
                child.Start();
                child.BeginOutputReadLine();
                child.BeginErrorReadLine();
                child.WaitForExit();
                if (child.ExitCode != 0)
                    throw new InvalidOperationException(errors.Length > 0 ? errors.ToString().Trim() : "Setup could not complete this step. See details below.");
            }
        }

        private static bool Writable(string folder)
        {
            try
            {
                string path = Path.Combine(folder, ".sr2delirium-" + Guid.NewGuid().ToString("N") + ".tmp");
                using (new FileStream(path, FileMode.CreateNew, FileAccess.Write, FileShare.None, 1, FileOptions.DeleteOnClose)) { }
                return true;
            }
            catch (UnauthorizedAccessException) { return false; }
        }

        private static void CheckClosed(string sr2)
        {
            foreach (Process process in Process.GetProcessesByName("SR2_pc"))
            {
                using (process)
                {
                    try
                    {
                        if (!String.Equals(Path.GetDirectoryName(process.MainModule.FileName), sr2.TrimEnd('\\'), StringComparison.OrdinalIgnoreCase)) continue;
                    }
                    catch (InvalidOperationException) { continue; }
                    catch (Win32Exception) { }
                    throw new InvalidOperationException("Close Saints Row 2, then try again.");
                }
            }
        }

        private static bool Elevated()
        {
            using (var id = WindowsIdentity.GetCurrent())
                return new WindowsPrincipal(id).IsInRole(WindowsBuiltInRole.Administrator);
        }

        private static void Apply(string folder, bool remove, string sr2, string gta, string data, Action<string> report, bool withJuiced)
        {
            CheckClosed(sr2);
            var args = new List<string> { "-GameDir", sr2 };
            if (remove) args.Add("-Uninstall");
            else args.AddRange(new[] { "-GtaIV", gta, "-Data", data, "-InstallLoader", "-PreparedDataOnly" });
            if (withJuiced) args.Add("-IncludeJuiced");
            Script(folder, "Manage-Mod.ps1", args, report);
        }

        internal static void Run(bool remove, string sr2Path, string gtaPath, Action<string> report, bool withJuiced = false)
        {
            string sr2 = GameFolders.Locate(sr2Path, "SR2_pc.exe");
            if (sr2 == null) throw new ArgumentException("Select the Saints Row 2 folder containing SR2_pc.exe.");
            CheckClosed(sr2);
            string gta = "", data = "";
            if (remove && !File.Exists(Path.Combine(sr2, Receipt)))
                throw new InvalidOperationException("Setup has no installed files recorded for this game folder.");
            bool admin = Elevated();
            string folder = Extract(admin);
            try
            {
                if (!remove)
                {
                    gta = GameFolders.Locate(gtaPath, "GTAIV.exe");
                    if (gta == null) throw new ArgumentException("Select the Grand Theft Auto IV folder containing GTAIV.exe.");
                    data = GameFolders.Setting(sr2, "Data") ?? Path.Combine(Environment.GetEnvironmentVariable("LOCALAPPDATA"), @"SR2Delirium\data");
                    report("Checking the game versions and Microsoft runtime...");
                    var prepare = new List<string> { "-GameDir", sr2, "-GtaIV", gta, "-Data", data };
                    if (withJuiced) prepare.Add("-IncludeJuiced");
                    Script(folder, "Setup-Prepare.ps1", prepare, report);
                }
                report(remove ? "Removing recorded mod files..." : "Installing the mod files and checking the ASI loader...");
                string scripts = Path.Combine(sr2, "scripts");
                if (admin || (Writable(sr2) && (!Directory.Exists(scripts) || Writable(scripts))))
                    Apply(folder, remove, sr2, gta, data, report, withJuiced);
                else
                {
                    report("Windows needs permission to update the selected game folder.");
                    var info = new ProcessStartInfo(Application.ExecutablePath,
                        Arguments(new[] { "--apply", remove ? "remove" : (withJuiced ? "install-juiced" : "install"), sr2, gta, data }));
                    info.WorkingDirectory = Environment.SystemDirectory;
                    info.UseShellExecute = true;
                    info.Verb = "runas";
                    using (Process worker = Process.Start(info))
                    {
                        worker.WaitForExit();
                        if (worker.ExitCode != 0) throw new InvalidOperationException("The game folder could not be updated. See the error from the installer window.");
                    }
                }
                report(remove ? Removed : (withJuiced ? JuicedDone : Done));
            }
            finally { Clean(folder); }
        }

        [STAThread]
        private static int Main(string[] args)
        {
            Application.EnableVisualStyles();
            Application.SetCompatibleTextRenderingDefault(false);
            try
            {
                if (args.Length == 0) { Application.Run(new SetupWindow()); return 0; }
                if (args.Length == 5 && args[0] == "--apply" && (args[1] == "remove" || args[1] == "install" || args[1] == "install-juiced") && Elevated())
                {
                    string sr2 = GameFolders.Locate(args[2], "SR2_pc.exe");
                    if (sr2 == null) throw new ArgumentException("The selected Saints Row 2 executable was not found.");
                    string folder = Extract(true);
                    try { Apply(folder, args[1] == "remove", sr2, args[3], args[4], delegate { }, args[1] == "install-juiced"); }
                    finally { Clean(folder); }
                    return 0;
                }
                if (args.Length == 3 && (args[0] == "--install" || args[0] == "--install-with-juiced"))
                { Run(false, args[1], args[2], Console.WriteLine, args[0] == "--install-with-juiced"); return 0; }
                if (args.Length == 2 && args[0] == "--remove") { Run(true, args[1], "", Console.WriteLine); return 0; }
                throw new ArgumentException("Open the installer, use --install or --install-with-juiced followed by both game folders, or use --remove followed by the SR2 folder.");
            }
            catch (Exception ex)
            {
                if (args.Length == 0 || args[0] == "--apply")
                    MessageBox.Show(ex.Message, "Delirium Physics setup", MessageBoxButtons.OK, MessageBoxIcon.Error);
                else Console.Error.WriteLine(ex.Message);
                return 1;
            }
        }
    }
}

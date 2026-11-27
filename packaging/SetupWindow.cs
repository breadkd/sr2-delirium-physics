using System;
using System.ComponentModel;
using System.Drawing;
using System.IO;
using System.Linq;
using System.Windows.Forms;

namespace SR2Delirium.Setup
{
    internal sealed class SetupWindow : Form
    {
        private readonly TextBox sr2 = new TextBox();
        private readonly TextBox gta = new TextBox();
        private readonly Button install = new Button();
        private readonly Button juiced = new Button();
        private readonly Button remove = new Button();
        private readonly Button close = new Button();
        private readonly ProgressBar progress = new ProgressBar();
        private readonly Label status = new Label();
        private readonly TextBox details = new TextBox();
        private readonly TableLayoutPanel paths = new TableLayoutPanel();
        private bool busy;

        internal SetupWindow()
        {
            Text = "Delirium Physics setup";
            Font = new Font("Segoe UI", 9F);
            AutoScaleMode = AutoScaleMode.Dpi;
            StartPosition = FormStartPosition.CenterScreen;
            ClientSize = new Size(660, 450);
            MinimumSize = new Size(560, 455);
            var page = new TableLayoutPanel { Dock = DockStyle.Fill, Padding = new Padding(20, 16, 20, 14), RowCount = 7, ColumnCount = 1 };
            page.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 100));
            for (int i = 0; i < 7; i++) page.RowStyles.Add(i == 5 ? new RowStyle(SizeType.Percent, 100) : new RowStyle(SizeType.AutoSize));
            Controls.Add(page);
            page.Controls.Add(new Label { Text = "Delirium Physics for Saints Row 2", AutoSize = true, Font = new Font(Font.FontFamily, 16F, FontStyle.Bold) }, 0, 0);
            page.Controls.Add(new Label { Text = "Delirium requires Juiced Patch. Choose Install with Juiced to download the official patch (9.3.2, 39 MiB), or use your existing Juiced installation.", AutoSize = true, Dock = DockStyle.Top, Margin = new Padding(3, 6, 3, 10) }, 0, 1);
            paths.AutoSize = true;
            paths.Dock = DockStyle.Top;
            paths.ColumnCount = 2;
            paths.RowCount = 4;
            paths.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 100));
            paths.ColumnStyles.Add(new ColumnStyle(SizeType.AutoSize));
            AddFolder(0, "Saints Row 2", sr2, "SR2_pc.exe");
            AddFolder(2, "Grand Theft Auto IV", gta, "GTAIV.exe");
            page.Controls.Add(paths, 0, 2);
            progress.Dock = DockStyle.Fill;
            progress.Height = 8;
            progress.Margin = new Padding(3, 10, 3, 4);
            page.Controls.Add(progress, 0, 3);
            status.Text = "Ready to install.";
            status.AutoSize = true;
            status.Dock = DockStyle.Top;
            page.Controls.Add(status, 0, 4);
            details.Multiline = true;
            details.ReadOnly = true;
            details.ScrollBars = ScrollBars.Vertical;
            details.AccessibleName = "Setup details";
            details.Dock = DockStyle.Fill;
            details.BackColor = SystemColors.Window;
            page.Controls.Add(details, 0, 5);
            var buttons = new FlowLayoutPanel { Dock = DockStyle.Fill, AutoSize = true, WrapContents = true, FlowDirection = FlowDirection.RightToLeft, Margin = new Padding(0, 8, 0, 0) };
            install.Text = "Use installed Juiced";
            juiced.Text = "Install with Juiced";
            remove.Text = "Remove";
            close.Text = "Close";
            foreach (Button button in new[] { juiced, install, remove, close }) { button.AutoSize = true; buttons.Controls.Add(button); }
            page.Controls.Add(buttons, 0, 6);
            AcceptButton = juiced;
            close.Click += delegate { Close(); };
            install.Click += delegate { Start(false); };
            juiced.Click += delegate { Start(false, true); };
            remove.Click += delegate
            {
                if (MessageBox.Show(this, "Remove the recorded mod files from this Saints Row 2 folder?", "Remove Delirium Physics", MessageBoxButtons.YesNo, MessageBoxIcon.Question, MessageBoxDefaultButton.Button2) == DialogResult.Yes)
                    Start(true);
            };
            FormClosing += delegate(object sender, FormClosingEventArgs e) { if (busy && e.CloseReason == CloseReason.UserClosing) e.Cancel = true; };
            sr2.TextChanged += delegate { RefreshActions(); };
            sr2.Validated += delegate { UseSavedGta(); };
            Shown += delegate
            {
                try
                {
                    var libraries = GameFolders.SteamLibraries().ToList();
                    sr2.Text = GameFolders.FindSteam(libraries, "9480", "Saints Row 2", "SR2_pc.exe") ?? GameFolders.FindGog();
                    gta.Text = GameFolders.FindSteam(libraries, "12210", "Grand Theft Auto IV", "GTAIV.exe");
                    UseSavedGta();
                    if (String.IsNullOrEmpty(gta.Text))
                        gta.Text = GameFolders.Locate(Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.ProgramFilesX86), @"Rockstar Games\Grand Theft Auto IV"), "GTAIV.exe");
                }
                catch (Exception ex) { details.AppendText(ex.Message); }
                RefreshActions();
            };
        }

        private void AddFolder(int row, string title, TextBox box, string executable)
        {
            paths.Controls.Add(new Label { Text = title, AutoSize = true, Margin = new Padding(0, 3, 0, 0) }, 0, row);
            box.Dock = DockStyle.Fill;
            box.AccessibleName = title + " folder";
            box.Margin = new Padding(0, 4, 6, 4);
            paths.Controls.Add(box, 0, row + 1);
            var browse = new Button { Text = "Browse...", AutoSize = true, AccessibleName = "Browse for " + title };
            paths.Controls.Add(browse, 1, row + 1);
            browse.Click += delegate
            {
                using (var dialog = new OpenFileDialog { Title = "Locate " + executable, Filter = executable + "|" + executable, FileName = executable, RestoreDirectory = true })
                {
                    string selected = GameFolders.Locate(box.Text, executable);
                    if (selected != null) dialog.InitialDirectory = selected;
                    if (dialog.ShowDialog(this) == DialogResult.OK)
                    {
                        box.Text = Path.GetDirectoryName(dialog.FileName);
                        if (box == sr2) UseSavedGta();
                    }
                }
            };
        }

        private void UseSavedGta()
        {
            string game = GameFolders.Locate(sr2.Text, "SR2_pc.exe");
            if (game == null) return;
            try
            {
                string saved = GameFolders.Locate(GameFolders.Setting(game, "GTAIV"), "GTAIV.exe");
                if (saved != null) gta.Text = saved;
            }
            catch (Exception ex) { status.Text = ex.Message; }
        }

        private void RefreshActions()
        {
            string game = GameFolders.Locate(sr2.Text, "SR2_pc.exe");
            bool installed = game != null && File.Exists(Path.Combine(game, Installer.Receipt));
            install.Text = installed ? "Update / repair" : "Use installed Juiced";
            AcceptButton = installed ? install : juiced;
            install.Enabled = !busy;
            juiced.Enabled = !busy;
            remove.Enabled = !busy && installed;
            paths.Enabled = !busy;
            close.Enabled = !busy;
        }

        private void Start(bool uninstall, bool withJuiced = false)
        {
            string game = sr2.Text, gtaFolder = gta.Text;
            busy = true;
            RefreshActions();
            details.Clear();
            status.Text = uninstall ? "Removing the mod..." : "Preparing installation...";
            progress.Value = 0;
            progress.Style = ProgressBarStyle.Marquee;
            var job = new BackgroundWorker { WorkerReportsProgress = true };
            job.DoWork += delegate { Installer.Run(uninstall, game, gtaFolder, line => job.ReportProgress(0, line), withJuiced); };
            job.ProgressChanged += delegate(object sender, ProgressChangedEventArgs e)
            {
                string line = (string)e.UserState;
                details.AppendText(line + Environment.NewLine);
                if (line.EndsWith("...") && line.Length < 120) status.Text = line;
            };
            job.RunWorkerCompleted += delegate(object sender, RunWorkerCompletedEventArgs e)
            {
                progress.Style = ProgressBarStyle.Continuous;
                progress.Value = e.Error == null ? 100 : 0;
                if (e.Error == null) status.Text = uninstall ? Installer.Removed : (withJuiced ? Installer.JuicedDone : Installer.Done);
                else
                {
                    status.Text = "Setup stopped. Check the details and try again.";
                    if (!details.Text.Contains(e.Error.Message.Trim())) details.AppendText(e.Error.Message.Trim() + Environment.NewLine);
                }
                busy = false;
                RefreshActions();
                if (e.Error == null) close.Focus();
                job.Dispose();
            };
            job.RunWorkerAsync();
        }
    }
}

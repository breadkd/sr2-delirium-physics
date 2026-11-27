using System;
using System.Collections.Generic;
using System.IO;
using System.Text.RegularExpressions;
using Microsoft.Win32;

namespace SR2Delirium.Setup
{
    internal static class GameFolders
    {
        private static IEnumerable<string> Values(string path, string key)
        {
            if (!File.Exists(path)) yield break;
            string[] lines;
            try { lines = File.ReadAllLines(path); }
            catch (IOException) { yield break; }
            catch (UnauthorizedAccessException) { yield break; }
            var pair = new Regex("^\\s*\"" + key + "\"\\s+\"([^\"]+)\"", RegexOptions.IgnoreCase);
            foreach (string line in lines)
            {
                Match match = pair.Match(line);
                if (match.Success) yield return match.Groups[1].Value.Replace(@"\\", @"\");
            }
        }

        internal static IEnumerable<string> SteamLibraries()
        {
            var roots = new List<string>();
            roots.Add(Registry.GetValue(@"HKEY_CURRENT_USER\Software\Valve\Steam", "SteamPath", null) as string);
            roots.Add(Registry.GetValue(@"HKEY_LOCAL_MACHINE\SOFTWARE\Valve\Steam", "InstallPath", null) as string);
            roots.Add(Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.ProgramFilesX86), "Steam"));
            var seen = new HashSet<string>(StringComparer.OrdinalIgnoreCase);
            foreach (string root in roots)
            {
                if (String.IsNullOrWhiteSpace(root) || !Directory.Exists(root)) continue;
                string steam = Path.GetFullPath(root);
                if (seen.Add(steam)) yield return steam;
                foreach (string library in Values(Path.Combine(steam, @"steamapps\libraryfolders.vdf"), "path"))
                    if (Directory.Exists(library) && seen.Add(library)) yield return library;
            }
        }

        internal static string FindSteam(IEnumerable<string> libraries, string id, string standard, string executable)
        {
            foreach (string library in libraries)
            {
                string apps = Path.Combine(library, "steamapps");
                var folders = new List<string>(Values(Path.Combine(apps, "appmanifest_" + id + ".acf"), "installdir"));
                folders.Add(standard);
                foreach (string name in folders)
                {
                    string game = Path.Combine(apps, "common", name);
                    string match = Locate(game, executable);
                    if (match != null) return match;
                }
            }
            return null;
        }

        internal static string FindGog()
        {
            foreach (var view in new[] { RegistryView.Registry32, RegistryView.Registry64 })
            {
                using (var root = RegistryKey.OpenBaseKey(RegistryHive.LocalMachine, view))
                using (var games = root.OpenSubKey(@"SOFTWARE\GOG.com\Games"))
                {
                    if (games == null) continue;
                    foreach (string id in games.GetSubKeyNames())
                    using (var game = games.OpenSubKey(id))
                    {
                        if (game == null) continue;
                        string path = Locate(game.GetValue("path") as string, "SR2_pc.exe");
                        if (path != null) return path;
                    }
                }
            }
            string programs = Environment.GetFolderPath(Environment.SpecialFolder.ProgramFilesX86);
            return Locate(Path.Combine(programs, @"GOG Galaxy\Games\Saints Row 2"), "SR2_pc.exe")
                ?? Locate(Path.Combine(Path.GetPathRoot(programs), @"GOG Games\Saints Row 2"), "SR2_pc.exe");
        }

        internal static string Locate(string path, string executable)
        {
            if (String.IsNullOrWhiteSpace(path)) return null;
            try
            {
                path = Path.GetFullPath(path.Trim().Trim('"'));
                if (File.Exists(path) && String.Equals(Path.GetFileName(path), executable, StringComparison.OrdinalIgnoreCase))
                    return Path.GetDirectoryName(path);
                if (File.Exists(Path.Combine(path, executable))) return path;
                if (executable == "GTAIV.exe" && File.Exists(Path.Combine(path, "GTAIV", executable)))
                    return Path.Combine(path, "GTAIV");
            }
            catch (ArgumentException) { }
            catch (NotSupportedException) { }
            catch (IOException) { }
            return null;
        }

        internal static string Setting(string sr2, string key)
        {
            if (String.IsNullOrEmpty(sr2)) return null;
            string file = Path.Combine(sr2, "SR2Delirium.ini");
            if (!File.Exists(file)) return null;
            bool active = false;
            string value = null;
            foreach (string line in File.ReadAllLines(file))
            {
                string entry = line.Trim();
                if (entry.StartsWith("["))
                {
                    active = entry.Equals("[Delirium]", StringComparison.OrdinalIgnoreCase);
                    continue;
                }
                int equals = entry.IndexOf('=');
                if (active && equals >= 0 && entry.Substring(0, equals).Trim().Equals(key, StringComparison.OrdinalIgnoreCase))
                {
                    string path = entry.Substring(equals + 1).Trim().Trim('"');
                    if (path.Length > 0) value = Path.GetFullPath(Path.Combine(sr2, path));
                }
            }
            return value;
        }
    }
}

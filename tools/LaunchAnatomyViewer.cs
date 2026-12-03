using System;
using System.Diagnostics;
using System.IO;
using System.Windows.Forms;

internal static class LaunchAnatomyViewer
{
    private const string ViewerExecutable = "AnatomyViewer.exe";

    [STAThread]
    private static int Main()
    {
        string folder = AppDomain.CurrentDomain.BaseDirectory;
        string executable = Path.Combine(folder, ViewerExecutable);

        try
        {
            if (!File.Exists(executable))
                throw new FileNotFoundException("Extract the entire ZIP to a folder before opening the viewer.", ViewerExecutable);

            ProcessStartInfo options = new ProcessStartInfo(executable);
            options.WorkingDirectory = folder;
            options.UseShellExecute = false;
            using (Process viewer = Process.Start(options))
            {
                if (viewer == null)
                    throw new InvalidOperationException("Windows did not start the viewer.");
            }
            return 0;
        }
        catch (Exception error)
        {
            MessageBox.Show(error.Message, "Anatomy Viewer", MessageBoxButtons.OK, MessageBoxIcon.Error);
            return 1;
        }
    }
}

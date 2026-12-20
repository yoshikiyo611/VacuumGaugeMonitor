//*****************************************************************************
// ファイル名:       VacuumGaugeUpdater.cs
// 説明:            VacuumGauge ファームウェア更新ツール
//                  exe に uf2 ファイルをドラッグ＆ドロップすると、USB接続の VacuumGauge を
//                  BOOTSELモードで再起動し、USBドライブ (RPI-RP2) に uf2 を書き込む
// ビルド:          build.cmd (Windows 標準の .NET Framework 4 の csc.exe を使用)
//*****************************************************************************
using System;
using System.Collections.Generic;
using System.IO;
using System.IO.Ports;
using System.Management;
using System.Text;
using System.Threading;

static class VacuumGaugeUpdater
{
    // Raspberry Pi Pico (pico-sdk の USB CDC) の VID / PID
    const string PicoVidPid = "VID_2E8A&PID_000A";

    // UF2 フォーマット
    const int  Uf2BlockSize      = 512;
    const uint Uf2MagicStart0    = 0x0A324655;
    const uint Uf2MagicStart1    = 0x9E5D5157;
    const uint Uf2MagicEnd       = 0x0AB16F30;
    const uint Uf2FlagFamilyId   = 0x00002000;
    const uint Uf2FamilyRp2040   = 0xE48BFF56;
    const string ProgramName     = "VacuumGauge";   // uf2 に含まれるプログラム名 (binary info)

    // 待ち時間
    const int DriveTimeoutMs     = 15000;           // BOOTSEL ドライブが見えるまで
    const int PortTimeoutMs      = 15000;           // 書き込み後に COM ポートが戻るまで
    const int ReplyTimeoutMs     = 1000;            // コマンドの応答

    static int Main(string[] args)
    {
        int rc;
        try {
            rc = Run(args);
        } catch (Exception ex) {
            Console.WriteLine();
            Console.WriteLine("エラー: " + ex.Message);
            rc = 1;
        }
        Console.WriteLine();
        Console.WriteLine(rc == 0 ? "完了しました。" : "ファームウェアを更新できませんでした。");
        Console.WriteLine("Enter キーを押すと終了します。");
        Console.ReadLine();
        return rc;
    }

    static int Run(string[] args)
    {
        Console.WriteLine("VacuumGauge ファームウェア更新ツール");
        Console.WriteLine();

        if (args.Length != 1) {
            Console.WriteLine("使い方: 更新用の uf2 ファイルを、この exe にドラッグ＆ドロップしてください。");
            Console.WriteLine("        (コマンドラインでは VacuumGaugeUpdater.exe <ファイル.uf2>)");
            return 1;
        }

        // 1. uf2 ファイルを確認
        string uf2Path = args[0];
        byte[] uf2 = File.ReadAllBytes(uf2Path);
        Console.WriteLine("ファイル: " + Path.GetFileName(uf2Path) + " (" + uf2.Length + " バイト)");
        string error = CheckUf2(uf2);
        if (error != null) {
            Console.WriteLine("uf2 ファイルが正しくありません: " + error);
            return 1;
        }
        if (!ContainsAscii(uf2, ProgramName)) {
            Console.WriteLine("このファイルは VacuumGauge のファームウェアではないようです。");
            if (!AskYes("それでも書き込みますか？ (y/N): ")) {
                return 1;
            }
        }

        // 2. BOOTSEL ドライブを用意 (すでに BOOTSEL モードならそのまま使う)
        string drive = FindBootDrive();
        if (drive == null) {
            string port = SelectPort();
            if (port == null) {
                return 1;
            }

            string version = QueryVersion(port);
            Console.WriteLine("現在のバージョン: " + (version ?? "(不明)"));

            Console.WriteLine("BOOTSEL モードで再起動しています...");
            SendBootsel(port);
            drive = WaitForBootDrive(5000);
            if (drive == null) {
                // bootsel コマンドのない古いファームウェア: pico-sdk 標準の 1200bps リセットを使う
                Touch1200(port);
                drive = WaitForBootDrive(DriveTimeoutMs);
            }
            if (drive == null) {
                Console.WriteLine("USB ドライブ (RPI-RP2) が見つかりません。");
                Console.WriteLine("BOOTSEL ボタンを押しながら USB を接続してから、もう一度実行してください。");
                return 1;
            }
        }
        Console.WriteLine("USB ドライブ: " + drive);

        // 3. 書き込み (コピーが終わるとデバイスが自動で再起動する)
        Console.WriteLine("書き込んでいます...");
        CopyUf2(uf2, Path.Combine(drive, Path.GetFileName(uf2Path)));

        // 4. 再起動後のバージョンを確認
        Console.WriteLine("再起動を待っています...");
        string newPort = WaitForPort(PortTimeoutMs);
        if (newPort == null) {
            Console.WriteLine("書き込みましたが、再起動後の COM ポートが見つかりません。表示を確認してください。");
            return 0;
        }
        string newVersion = null;
        for (int i = 0; i < 5 && newVersion == null; i++) {
            Thread.Sleep(500);  // USB の列挙直後はポートを開けないことがある
            newVersion = QueryVersion(newPort);
        }
        Console.WriteLine("新しいバージョン: " + (newVersion ?? "(不明)") + " (" + newPort + ")");
        return 0;
    }

    //=========================================================================
    // uf2 ファイル
    //=========================================================================
    // 正しい RP2040 用 uf2 なら null、そうでなければ理由を返す
    static string CheckUf2(byte[] data)
    {
        if (data.Length == 0 || data.Length % Uf2BlockSize != 0) {
            return "サイズが 512 バイトの倍数ではありません";
        }
        int blocks = data.Length / Uf2BlockSize;
        for (int i = 0; i < blocks; i++) {
            int b = i * Uf2BlockSize;
            if (ReadU32(data, b) != Uf2MagicStart0 || ReadU32(data, b + 4) != Uf2MagicStart1 ||
                ReadU32(data, b + Uf2BlockSize - 4) != Uf2MagicEnd) {
                return "UF2 ブロック " + i + " が壊れています";
            }
            uint flags = ReadU32(data, b + 8);
            if ((flags & Uf2FlagFamilyId) != 0 && ReadU32(data, b + 28) != Uf2FamilyRp2040) {
                return "RP2040 (Raspberry Pi Pico) 用ではありません";
            }
        }
        return null;
    }

    static uint ReadU32(byte[] data, int offset)
    {
        return BitConverter.ToUInt32(data, offset);
    }

    static bool ContainsAscii(byte[] data, string text)
    {
        byte[] pattern = Encoding.ASCII.GetBytes(text);
        for (int i = 0; i + pattern.Length <= data.Length; i++) {
            int j = 0;
            while (j < pattern.Length && data[i + j] == pattern[j]) {
                j++;
            }
            if (j == pattern.Length) {
                return true;
            }
        }
        return false;
    }

    // ドライブへのコピー。最後のブロックを書くとデバイスが再起動するため、
    // その直後に Windows が書き込みエラーを返すことがあるが、ドライブが消えていれば成功とみなす
    static void CopyUf2(byte[] data, string dest)
    {
        try {
            using (FileStream fs = new FileStream(dest, FileMode.Create, FileAccess.Write, FileShare.None, 4096,
                                                  FileOptions.WriteThrough)) {
                fs.Write(data, 0, data.Length);
                fs.Flush(true);
            }
        } catch (IOException) {
            Thread.Sleep(1000);
            if (FindBootDrive() != null) {
                throw;  // ドライブが残っている = 本当に書き込めなかった
            }
        }
    }

    //=========================================================================
    // BOOTSEL ドライブ (RPI-RP2)
    //=========================================================================
    static string FindBootDrive()
    {
        foreach (DriveInfo d in DriveInfo.GetDrives()) {
            try {
                if (d.DriveType != DriveType.Removable || !d.IsReady) {
                    continue;
                }
                string info = Path.Combine(d.RootDirectory.FullName, "INFO_UF2.TXT");
                if (File.Exists(info) && File.ReadAllText(info).Contains("RPI-RP2")) {
                    return d.RootDirectory.FullName;
                }
            } catch (IOException) {
                // 列挙中に消えたドライブは無視
            } catch (UnauthorizedAccessException) {
            }
        }
        return null;
    }

    static string WaitForBootDrive(int timeoutMs)
    {
        DateTime limit = DateTime.Now.AddMilliseconds(timeoutMs);
        while (DateTime.Now < limit) {
            string drive = FindBootDrive();
            if (drive != null) {
                return drive;
            }
            Thread.Sleep(250);
        }
        return null;
    }

    //=========================================================================
    // COM ポート
    //=========================================================================
    // 接続されている Pico の COM ポート名の一覧
    static List<string> FindPicoPorts()
    {
        List<string> ports = new List<string>();
        string query = "SELECT Name, PNPDeviceID FROM Win32_PnPEntity WHERE PNPDeviceID LIKE 'USB\\\\" +
                       PicoVidPid + "%' AND Name LIKE '%(COM%'";
        using (ManagementObjectSearcher searcher = new ManagementObjectSearcher(query)) {
            foreach (ManagementObject mo in searcher.Get()) {
                string name = (string)mo["Name"];
                int start = name.LastIndexOf("(COM");
                int end = name.IndexOf(')', start);
                if (start >= 0 && end > start) {
                    ports.Add(name.Substring(start + 1, end - start - 1));
                }
            }
        }
        ports.Sort();
        return ports;
    }

    static string SelectPort()
    {
        List<string> ports = FindPicoPorts();
        if (ports.Count == 0) {
            Console.WriteLine("VacuumGauge が見つかりません。USB ケーブルの接続を確認してください。");
            return null;
        }
        if (ports.Count == 1) {
            Console.WriteLine("COM ポート: " + ports[0]);
            return ports[0];
        }
        Console.WriteLine("Raspberry Pi Pico が複数接続されています:");
        for (int i = 0; i < ports.Count; i++) {
            string version = QueryVersion(ports[i]);
            Console.WriteLine("  " + (i + 1) + ": " + ports[i] + "  " + (version ?? ""));
        }
        Console.Write("更新する番号を入力してください: ");
        int n;
        if (!int.TryParse(Console.ReadLine(), out n) || n < 1 || n > ports.Count) {
            return null;
        }
        return ports[n - 1];
    }

    static string WaitForPort(int timeoutMs)
    {
        DateTime limit = DateTime.Now.AddMilliseconds(timeoutMs);
        while (DateTime.Now < limit) {
            List<string> ports = FindPicoPorts();
            if (ports.Count > 0) {
                return ports[0];
            }
            Thread.Sleep(500);
        }
        return null;
    }

    static SerialPort OpenPort(string name, int baud)
    {
        SerialPort sp = new SerialPort(name, baud);
        sp.NewLine = "\r\n";
        sp.ReadTimeout = ReplyTimeoutMs;
        sp.WriteTimeout = ReplyTimeoutMs;
        sp.DtrEnable = true;
        sp.RtsEnable = true;
        try {
            sp.Open();
        } catch (UnauthorizedAccessException) {
            throw new Exception(name + " を開けません。ターミナルソフトなどで使用中なら閉じてください。");
        }
        return sp;
    }

    // ポートを確実に閉じる
    // SerialPort.Close() は内部でまず Flush するため、デバイスが USB から消えた後だと例外になり、
    // ポートのハンドルが閉じられずに残る (ツールを終了するまで他のソフトからポートを開けなくなる)。
    // そのため BaseStream も直接閉じ、残ったハンドルはファイナライザで解放させる
    static void ClosePort(SerialPort sp)
    {
        Stream stream = null;
        try {
            if (sp.IsOpen) {
                stream = sp.BaseStream;
            }
        } catch (Exception) {
        }
        try {
            sp.Close();
        } catch (Exception) {
        }
        if (stream != null) {
            try {
                stream.Close();
            } catch (Exception) {
            }
        }
        GC.Collect();
        GC.WaitForPendingFinalizers();
    }

    // ver? の応答 (古いファームウェアなど、取得できなければ null)
    static string QueryVersion(string port)
    {
        SerialPort sp = null;
        try {
            sp = OpenPort(port, 115200);
            Thread.Sleep(100);
            sp.DiscardInBuffer();
            sp.Write("ver?\r\n");
            string reply = sp.ReadLine().Trim();
            if (reply.Length == 0 || reply.StartsWith("Unknown")) {
                return null;
            }
            return reply;
        } catch (TimeoutException) {
            return null;
        } catch (IOException) {
            return null;
        } finally {
            if (sp != null) {
                ClosePort(sp);
            }
        }
    }

    // bootsel コマンドを送ってすぐにポートを閉じる
    // (ファームウェアは応答後 200ms 待ってから再起動するので、デバイスが消える前に閉じ終わる)
    static void SendBootsel(string port)
    {
        SerialPort sp = null;
        try {
            sp = OpenPort(port, 115200);
            sp.Write("bootsel\r\n");
            sp.BaseStream.Flush();
        } catch (IOException) {
        } catch (InvalidOperationException) {
        } finally {
            if (sp != null) {
                ClosePort(sp);
            }
        }
    }

    // pico-sdk の stdio_usb は、ボーレート 1200bps でポートを開くと BOOTSEL モードで再起動する
    // (開いた瞬間に再起動するため、閉じるときにはデバイスが消えている)
    static void Touch1200(string port)
    {
        SerialPort sp = null;
        try {
            sp = OpenPort(port, 1200);
        } catch (Exception) {
            // ポートがすでに消えている場合
        } finally {
            if (sp != null) {
                ClosePort(sp);
            }
        }
    }

    static bool AskYes(string prompt)
    {
        Console.Write(prompt);
        string answer = Console.ReadLine();
        return answer != null && answer.Trim().ToLower() == "y";
    }
}

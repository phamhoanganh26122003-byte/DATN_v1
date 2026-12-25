using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Runtime.InteropServices;
using System.Text;
using System.Threading;
using SolidWorks.Interop.sldworks;
using SolidWorks.Interop.swconst;

class ManifestItem
{
    public string CadBase;
    public int Count;
    public double TargetG; // < 0 means SKIP
    public string Path;
    public string Note;
}

class ReportRow
{
    public string CadBase;
    public int Count;
    public string Action;
    public double MassBeforeG;
    public double TargetG;
    public double MassAfterG;
    public double ErrG;
    public string SwVersion;
    public string Status;
    public string Path;
}

class ApplyMassToSolidWorks
{
    [DllImport("user32.dll", SetLastError = true)]
    static extern IntPtr FindWindow(string lpClassName, string lpWindowName);

    [DllImport("user32.dll")]
    static extern bool PostMessage(IntPtr hWnd, uint Msg, IntPtr wParam, IntPtr lParam);

    static void DismissWelcome()
    {
        IntPtr hw = FindWindow("swWelcomeScreen", null);
        if (hw != IntPtr.Zero) PostMessage(hw, 0x0010, IntPtr.Zero, IntPtr.Zero);
    }

    static List<ManifestItem> LoadManifest(string tsvPath)
    {
        if (!File.Exists(tsvPath))
            throw new FileNotFoundException("Khong tim thay mass_manifest.tsv", tsvPath);

        var items = new List<ManifestItem>();
        string[] lines = File.ReadAllLines(tsvPath, Encoding.UTF8);
        for (int i = 1; i < lines.Length; i++)
        {
            string ln = lines[i].Trim();
            if (string.IsNullOrEmpty(ln)) continue;
            string[] cols = ln.Split('\t');
            if (cols.Length < 4)
                throw new FormatException("Dong manifest khong hop le tai dong " + (i + 1) + ": " + ln);

            var it = new ManifestItem();
            it.CadBase = cols[0].Trim();
            it.Count = int.Parse(cols[1].Trim(), CultureInfo.InvariantCulture);
            it.TargetG = double.Parse(cols[2].Trim(), CultureInfo.InvariantCulture);
            it.Path = Path.GetFullPath(cols[3].Trim());
            it.Note = cols.Length > 4 ? cols[4].Trim() : "";
            items.Add(it);
        }
        return items;
    }

    static ISldWorks ConnectOrLaunchSolidWorks()
    {
        ISldWorks sw = null;
        try
        {
            sw = (ISldWorks)Marshal.GetActiveObject("SldWorks.Application");
            Console.WriteLine("[SW] Da ket noi vao phien SOLIDWORKS dang mo.");
            return sw;
        }
        catch { }

        string exe1 = @"C:\Program Files\SOLIDWORKS Corp\SOLIDWORKS (2)\SLDWORKS.exe";
        string exe2 = @"C:\Program Files\SOLIDWORKS Corp\SOLIDWORKS\SLDWORKS.exe";
        string swExe = File.Exists(exe1) ? exe1 : exe2;
        if (!File.Exists(swExe))
            throw new FileNotFoundException("Khong tim thay SLDWORKS.exe", swExe);

        if (Process.GetProcessesByName("SLDWORKS").Length == 0)
        {
            Console.WriteLine("[SW] Dang khoi dong SOLIDWORKS: " + swExe);
            ProcessStartInfo psi = new ProcessStartInfo(swExe);
            psi.UseShellExecute = true;
            Process.Start(psi);
        }

        for (int sec = 1; sec <= 90; sec++)
        {
            DismissWelcome();
            Thread.Sleep(1000);
            try
            {
                sw = (ISldWorks)Marshal.GetActiveObject("SldWorks.Application");
                if (sw != null)
                {
                    Console.WriteLine("[SW] Da ket noi SOLIDWORKS sau " + sec + " s (Rev " + sw.RevisionNumber() + ").");
                    return sw;
                }
            }
            catch { }
        }
        throw new TimeoutException("Qua 90s khong ket noi duoc SldWorks.Application qua COM.");
    }

    static double ReadMassKg(IModelDoc2 doc)
    {
        IMassProperty2 mp = (IMassProperty2)doc.Extension.CreateMassProperty2();
        mp.UseSystemUnits = true;
        mp.Recalculate();
        return mp.Mass;
    }

    static void SetCustomProps(IModelDoc2 doc, string fn, double massKg, string label)
    {
        try
        {
            CustomPropertyManager cpm = doc.Extension.get_CustomPropertyManager("");
            cpm.Add3("Weight", (int)swCustomInfoType_e.swCustomInfoText, "\"SW-Mass@" + fn + "\"",
                (int)swCustomPropertyAddOption_e.swCustomPropertyDeleteAndAdd);
            cpm.Add3("Mass (kg)", (int)swCustomInfoType_e.swCustomInfoText,
                massKg.ToString("F4", CultureInfo.InvariantCulture) + " kg (" + label + ")",
                (int)swCustomPropertyAddOption_e.swCustomPropertyDeleteAndAdd);
        }
        catch { }
    }

    static string LastVH(ISldWorks sw, string f)
    {
        try
        {
            object[] vh = (object[])sw.VersionHistory(f);
            return vh != null && vh.Length > 0 ? vh[vh.Length - 1].ToString() : "null";
        }
        catch { return "err"; }
    }

    static bool SaveAs2024Copy(IModelDoc2 doc, string srcRoot, string dstRoot, string dstMain, out int swE, out int swW)
    {
        swE = 0; swW = 0;
        srcRoot = srcRoot.TrimEnd('\\');
        dstRoot = dstRoot.TrimEnd('\\');
        IAdvancedSaveAsOptions adv = (IAdvancedSaveAsOptions)doc.Extension.GetAdvancedSaveAsOptions(0);
        object idsO, namesO, dirsO;
        adv.GetItemsNameAndPath(out idsO, out namesO, out dirsO);
        int[] ids = idsO as int[];
        string[] nms = namesO as string[];
        string[] drs = dirsO as string[];
        if (drs != null)
        {
            for (int i = 0; i < drs.Length; i++)
            {
                string dClean = drs[i].TrimEnd('\\');
                string td = dClean.StartsWith(srcRoot, StringComparison.OrdinalIgnoreCase)
                    ? dstRoot + dClean.Substring(srcRoot.Length)
                    : Path.GetDirectoryName(dstMain);
                Directory.CreateDirectory(td);
                drs[i] = td.TrimEnd('\\') + "\\";
            }
            adv.ModifyItemsNameAndPath(ids, nms, drs);
        }
        adv.SaveAsPreviousVersion = 17000; // SOLIDWORKS 2024 compatibility!
        adv.SaveAllAsCopy = true;
        Directory.CreateDirectory(Path.GetDirectoryName(dstMain));
        return doc.Extension.SaveAs3(dstMain, 0, 1, null, adv, ref swE, ref swW);
    }

    static void Main(string[] args)
    {
        bool dryRun = false;
        foreach (string a in args)
        {
            if (string.Equals(a, "--dry-run", StringComparison.OrdinalIgnoreCase))
                dryRun = true;
        }

        string baseDir = AppDomain.CurrentDomain.BaseDirectory;
        string manifestPath = Path.Combine(baseDir, "mass_manifest.tsv");
        string robotDir = Path.GetFullPath(Path.Combine(baseDir, "..")).TrimEnd('\\');
        string asmPath = Path.Combine(robotDir, "canh_tay_robot_6dof.SLDASM");
        string reportPath = Path.Combine(baseDir, "solidworks_mass_update_report.csv");

        List<ManifestItem> items = LoadManifest(manifestPath);
        Console.WriteLine("=== CAP NHAT KHOI LUONG VAO SOLIDWORKS (BAO TOAN DINH DANG SW 2024) ===");
        Console.WriteLine("Manifest : " + manifestPath + " (" + items.Count + " file .SLDPRT duy nhat)");
        Console.WriteLine("Assembly : " + asmPath);

        int missingFiles = 0;
        double expectedAppliedKg = 0.0;
        int applyCount = 0;
        int skipCount = 0;
        foreach (var it in items)
        {
            if (!File.Exists(it.Path))
            {
                Console.WriteLine("[THIEU FILE] " + it.Path);
                missingFiles++;
            }
            if (it.TargetG >= 0)
            {
                applyCount++;
                expectedAppliedKg += (it.Count * it.TargetG) / 1000.0;
            }
            else
            {
                skipCount++;
            }
        }
        if (!File.Exists(asmPath))
        {
            Console.WriteLine("[THIEU FILE] " + asmPath);
            missingFiles++;
        }
        if (missingFiles > 0)
        {
            Console.WriteLine("DUNG: Thieu " + missingFiles + " file CAD.");
            System.Environment.Exit(2);
        }

        Console.WriteLine(string.Format(CultureInfo.InvariantCulture,
            "Se cap nhat: {0}/{1} part | Skip: {2} part | Tong khoi luong muc tieu: {3:F4} kg ({4:F2} g)",
            applyCount, items.Count, skipCount, expectedAppliedKg, expectedAppliedKg * 1000.0));

        if (dryRun)
        {
            Console.WriteLine("\n--- DRY RUN TABLE ---");
            foreach (var it in items)
            {
                string act = it.TargetG >= 0
                    ? string.Format(CultureInfo.InvariantCulture, "APPLY {0,9:F4} g (x{1})", it.TargetG, it.Count)
                    : "SKIP  (giu CAD)";
                Console.WriteLine(string.Format("  {0,-28} | {1} | {2}", it.CadBase, act, it.Note));
            }
            Console.WriteLine("DRY_RUN_OK=True");
            return;
        }

        // 1. Backup tat ca .SLDPRT va .SLDASM truoc khi sua
        string stamp = DateTime.Now.ToString("yyyyMMdd_HHmmss");
        string bakDir = Path.Combine(baseDir, "backup_before_mass_" + stamp);
        Directory.CreateDirectory(bakDir);
        File.Copy(asmPath, Path.Combine(bakDir, Path.GetFileName(asmPath)), true);
        foreach (var it in items)
            File.Copy(it.Path, Path.Combine(bakDir, Path.GetFileName(it.Path)), true);
        Console.WriteLine("[BACKUP] Da sao luu " + (items.Count + 1) + " file CAD vao: " + bakDir);

        // 2. Ket noi SolidWorks & dong cac tai lieu dang mo de khong khoa file
        ISldWorks sw = ConnectOrLaunchSolidWorks();
        sw.Visible = true;
        DismissWelcome();
        sw.CloseAllDocuments(true);

        // 3. Stage sang C:\_tmp_stage25_mass de chinh OverrideMass tren SW2025 roi xuat SaveAsPreviousVersion=17000 (SW2024) ve robotDir
        string stage25 = @"C:\_tmp_stage25_mass";
        if (Directory.Exists(stage25)) Directory.Delete(stage25, true);
        Directory.CreateDirectory(stage25);

        string stageAsm = Path.Combine(stage25, "canh_tay_robot_6dof.SLDASM");
        File.Copy(asmPath, stageAsm, true);
        var stageMap = new Dictionary<string, string>(StringComparer.OrdinalIgnoreCase);
        foreach (var it in items)
        {
            string rel = it.Path.Substring(robotDir.Length).TrimStart('\\');
            string stPath = Path.Combine(stage25, rel);
            Directory.CreateDirectory(Path.GetDirectoryName(stPath));
            File.Copy(it.Path, stPath, true);
            stageMap[it.CadBase] = stPath;
        }

        // Rewire stageAsm references from robotDir -> stage25
        string[] deps = (string[])sw.GetDocumentDependencies2(stageAsm, false, true, false);
        if (deps != null)
        {
            for (int i = 1; i < deps.Length; i += 2)
            {
                string depPath = deps[i];
                if (depPath.StartsWith(robotDir, StringComparison.OrdinalIgnoreCase))
                {
                    string newDep = stage25 + depPath.Substring(robotDir.Length);
                    if (File.Exists(newDep))
                        sw.ReplaceReferencedDocument(stageAsm, depPath, newDep);
                }
            }
        }

        var report = new List<ReportRow>();
        int okCnt = 0;
        int failCnt = 0;

        foreach (var it in items)
        {
            string stPart = stageMap[it.CadBase];
            var rr = new ReportRow { CadBase = it.CadBase, Count = it.Count, TargetG = it.TargetG, Path = it.Path };
            int err = 0, warn = 0;

            if (it.TargetG < 0)
            {
                rr.Action = "SKIP";
                IModelDoc2 dRead = sw.OpenDoc6(stPart, (int)swDocumentTypes_e.swDocPART, 1, "", ref err, ref warn);
                if (dRead != null)
                {
                    rr.MassBeforeG = ReadMassKg(dRead) * 1000.0;
                    rr.MassAfterG = rr.MassBeforeG;
                    rr.ErrG = 0.0;
                    dRead.ForceRebuild3(true);
                    dRead.SetSaveFlag();
                    int se = 0, swn = 0;
                    dRead.Save3(1, ref se, ref swn);
                    rr.Status = "SKIP_KEPT_CAD";
                    sw.CloseDoc(dRead.GetTitle());
                }
                else
                {
                    rr.Status = "SKIP_READ_ERR_" + err;
                }
                if (!LastVH(sw, stPart).StartsWith("18000["))
                {
                    IModelDoc2 pd2 = sw.OpenDoc6(stPart, 1, 1, "", ref err, ref warn);
                    string tmpP = stPart + ".tmp.SLDPRT";
                    int se2 = 0, sw2 = 0;
                    pd2.Extension.SaveAs3(tmpP, 0, 3, null, null, ref se2, ref sw2);
                    sw.CloseAllDocuments(true);
                    File.Delete(stPart); File.Move(tmpP, stPart);
                }
                report.Add(rr);
                continue;
            }

            rr.Action = "APPLY";
            IModelDoc2 doc = sw.OpenDoc6(stPart, (int)swDocumentTypes_e.swDocPART,
                (int)swOpenDocOptions_e.swOpenDocOptions_Silent, "", ref err, ref warn);
            if (doc == null)
            {
                rr.Status = "OPEN_FAIL_ERR_" + err;
                failCnt++;
                report.Add(rr);
                Console.WriteLine("  [FAIL] Mo khong duoc: " + it.CadBase + " err=" + err);
                continue;
            }

            try
            {
                rr.MassBeforeG = ReadMassKg(doc) * 1000.0;
                double targetKg = it.TargetG / 1000.0;

                IMassProperty2 mp = (IMassProperty2)doc.Extension.CreateMassProperty2();
                mp.UseSystemUnits = true;
                IMassPropertyOverrideOptions opts = (IMassPropertyOverrideOptions)mp.GetOverrideOptions();
                opts.OverrideMass = true;
                opts.OverrideCenterOfMass = false;
                opts.OverrideMomentsOfInertia = false;
                opts.SetOverrideMassValue(targetKg);
                int cfgOpt = (int)swInConfigurationOpts_e.swAllConfiguration;
                if (!mp.SetOverrideOptions(opts, cfgOpt, null))
                {
                    cfgOpt = (int)swInConfigurationOpts_e.swThisConfiguration;
                    mp.SetOverrideOptions(opts, cfgOpt, null);
                }

                try
                {
                    IMassProperty mp1 = (IMassProperty)doc.Extension.CreateMassProperty();
                    if (mp1 != null)
                    {
                        mp1.OverrideMass = true;
                        mp1.SetOverrideMassValue(targetKg, (int)swInConfigurationOpts_e.swAllConfiguration, null);
                    }
                }
                catch { }

                mp.Recalculate();
                double chkKg = mp.Mass;
                if (Math.Abs(chkKg - targetKg) > 0.0005)
                {
                    if (Math.Abs(chkKg - targetKg / 1000.0) < 0.0005)
                    {
                        opts.SetOverrideMassValue(targetKg * 1000.0);
                        mp.SetOverrideOptions(opts, cfgOpt, null);
                        mp.Recalculate();
                    }
                    else if (Math.Abs(chkKg - targetKg * 1000.0) < 0.5)
                    {
                        opts.SetOverrideMassValue(targetKg / 1000.0);
                        mp.SetOverrideOptions(opts, cfgOpt, null);
                        mp.Recalculate();
                    }
                }

                SetCustomProps(doc, Path.GetFileName(it.Path), targetKg, "Can thuc te");
                doc.ForceRebuild3(true);
                doc.SetSaveFlag();

                double afterKg = ReadMassKg(doc);
                rr.MassAfterG = afterKg * 1000.0;
                rr.ErrG = rr.MassAfterG - it.TargetG;

                int sErr = 0, sWarn = 0;
                bool saved = doc.Save3((int)swSaveAsOptions_e.swSaveAsOptions_Silent, ref sErr, ref sWarn);
                sw.CloseDoc(doc.GetTitle());

                // Ensure stage part is native 18000 before SaveAsPreviousVersion=17000 export
                if (!LastVH(sw, stPart).StartsWith("18000["))
                {
                    IModelDoc2 pd2 = sw.OpenDoc6(stPart, 1, 1, "", ref err, ref warn);
                    string tmpP = stPart + ".tmp.SLDPRT";
                    int se2 = 0, sw2 = 0;
                    pd2.Extension.SaveAs3(tmpP, 0, 3, null, null, ref se2, ref sw2);
                    sw.CloseAllDocuments(true);
                    File.Delete(stPart); File.Move(tmpP, stPart);
                }

                if (saved && Math.Abs(rr.ErrG) <= 0.5)
                {
                    rr.Status = "OK";
                    okCnt++;
                }
                else
                {
                    rr.Status = string.Format(CultureInfo.InvariantCulture,
                        "CHECK_saved={0}_err={1}_sErr={2}", saved, rr.ErrG.ToString("F2", CultureInfo.InvariantCulture), sErr);
                    failCnt++;
                }
            }
            catch (Exception ex)
            {
                try { sw.CloseAllDocuments(true); } catch { }
                rr.Status = "EXCEPTION: " + ex.Message;
                failCnt++;
            }

            report.Add(rr);
            Console.WriteLine(string.Format(CultureInfo.InvariantCulture,
                "  [{0}] {1,-28} | {2,8:F2} g -> {3,9:F4} g (muc tieu {4,9:F4} g)",
                rr.Status == "OK" ? "OK" : "FAIL", it.CadBase, rr.MassBeforeG, rr.MassAfterG, it.TargetG));
        }

        // 4. Rebuild stage Assembly & export stageAsm + all 26 .SLDPRT back to robotDir as SOLIDWORKS 2024 (17000)!
        int aErr = 0, aWarn = 0;
        IModelDoc2 dStageAsm = sw.OpenDoc6(stageAsm, (int)swDocumentTypes_e.swDocASSEMBLY,
            (int)swOpenDocOptions_e.swOpenDocOptions_Silent, "", ref aErr, ref aWarn);
        if (dStageAsm == null)
        {
            Console.WriteLine("[ASSEMBLY] LOI mo stageAsm err=" + aErr);
            System.Environment.Exit(3);
        }
        dStageAsm.ForceRebuild3(true);
        double stageAsmKg = ReadMassKg(dStageAsm);
        SetCustomProps(dStageAsm, "canh_tay_robot_6dof.SLDASM", stageAsmKg, "Full 6-DOF Robot - Can thuc te");
        dStageAsm.SetSaveFlag();
        int sa1 = 0, sw1 = 0;
        dStageAsm.Save3(1, ref sa1, ref sw1);

        // Remove target 26 SLDPRT + SLDASM in robotDir before SaveAs2024Copy writes fresh 17000[2024] copies
        if (File.Exists(asmPath)) File.Delete(asmPath);
        foreach (var it in items)
            if (File.Exists(it.Path)) File.Delete(it.Path);

        int e24 = 0, w24 = 0;
        bool ok24 = SaveAs2024Copy(dStageAsm, stage25, robotDir, asmPath, out e24, out w24);
        sw.CloseAllDocuments(true);
        Console.WriteLine(string.Format(CultureInfo.InvariantCulture,
            "\n[SW2024_EXPORT] SaveAsPreviousVersion(17000) -> ok={0} (err={1}, warn={2})", ok24, e24, w24));
        if (!ok24 || !File.Exists(asmPath))
        {
            Console.WriteLine("[RESTORE] Khoi phuc tu backup do SaveAs2024Copy loi...");
            File.Copy(Path.Combine(bakDir, Path.GetFileName(asmPath)), asmPath, true);
            foreach (var it in items)
                File.Copy(Path.Combine(bakDir, Path.GetFileName(it.Path)), it.Path, true);
            System.Environment.Exit(4);
        }

        // 5. Re-open final E:\datn\canh_tay_robot_new\canh_tay_robot_6dof.SLDASM to verify 17000[2024] & live mass!
        double sumFromPartsKg = 0.0;
        int not24Cnt = 0;
        foreach (var rr in report)
        {
            sumFromPartsKg += (rr.Count * rr.MassAfterG) / 1000.0;
            rr.SwVersion = LastVH(sw, rr.Path);
            if (!rr.SwVersion.StartsWith("17000["))
            {
                not24Cnt++;
                Console.WriteLine("  [WARN_VER] " + rr.CadBase + " -> " + rr.SwVersion);
            }
        }
        string asmVer = LastVH(sw, asmPath);
        if (!asmVer.StartsWith("17000[")) not24Cnt++;

        IModelDoc2 dFinalAsm = sw.OpenDoc6(asmPath, (int)swDocumentTypes_e.swDocASSEMBLY,
            (int)swOpenDocOptions_e.swOpenDocOptions_Silent, "", ref aErr, ref aWarn);
        double asmMassKg = -1.0;
        int mateErr = 0;
        if (dFinalAsm != null)
        {
            dFinalAsm.ForceRebuild3(false);
            asmMassKg = ReadMassKg(dFinalAsm);
            IFeature af = (IFeature)dFinalAsm.FirstFeature();
            while (af != null)
            {
                if (af.GetTypeName2() == "MateGroup")
                {
                    IFeature sf = (IFeature)af.GetFirstSubFeature();
                    while (sf != null)
                    {
                        bool iw = false;
                        if (sf.GetErrorCode2(out iw) != 0 && !iw) mateErr++;
                        sf = (IFeature)sf.GetNextSubFeature();
                    }
                }
                af = (IFeature)af.GetNextFeature();
            }
            try
            {
                dFinalAsm.ShowNamedView2("*Isometric", 7);
                dFinalAsm.ViewZoomtofit2();
                dFinalAsm.GraphicsRedraw2();
            }
            catch { }
            Console.WriteLine(string.Format(CultureInfo.InvariantCulture,
                "[FINAL_VERIFY] Assembly Mass = {0:F4} kg ({1:F2} g) | Sum 29 parts = {2:F4} kg | Diff = {3:F3} g | MateErr = {4} | AsmVer = {5} | Not2024 = {6}",
                asmMassKg, asmMassKg * 1000.0, sumFromPartsKg, (asmMassKg - sumFromPartsKg) * 1000.0, mateErr, asmVer, not24Cnt));
        }
        else
        {
            Console.WriteLine("[FINAL_VERIFY] LOI mo final SLDASM err=" + aErr);
            failCnt++;
        }

        try { if (Directory.Exists(stage25)) Directory.Delete(stage25, true); } catch { }

        // 6. Ghi bao cao CSV
        var sb = new StringBuilder();
        sb.AppendLine("cad_base,count,action,mass_before_g,target_g,mass_after_g,err_g,sw_version,status,sldprt_path");
        foreach (var rr in report)
        {
            sb.AppendLine(string.Format(CultureInfo.InvariantCulture,
                "{0},{1},{2},{3:F2},{4:F4},{5:F4},{6:F4},\"{7}\",\"{8}\",\"{9}\"",
                rr.CadBase, rr.Count, rr.Action, rr.MassBeforeG, rr.TargetG, rr.MassAfterG, rr.ErrG,
                rr.SwVersion ?? "", rr.Status.Replace("\"", "'"), rr.Path));
        }
        sb.AppendLine(string.Format(CultureInfo.InvariantCulture,
            "ASSEMBLY_TOTAL,29,REBUILD_EXPORT_SW2024,,{0:F4},{1:F4},{2:F4},\"{3}\",\"{4}\",\"{5}\"",
            sumFromPartsKg * 1000.0, asmMassKg * 1000.0, (asmMassKg - sumFromPartsKg) * 1000.0,
            asmVer, (failCnt == 0 && mateErr == 0 && not24Cnt == 0) ? "ALL_OK_SW2024" : "CHECK", asmPath));
        File.WriteAllText(reportPath, sb.ToString(), new UTF8Encoding(false));

        Console.WriteLine(string.Format(CultureInfo.InvariantCulture,
            "\nHOAN TAT: OK={0}/{1} | SKIP={2} | FAIL={3} | MateErr={4} | Not2024={5} | Bao cao: {6}",
            okCnt, applyCount, skipCount, failCnt, mateErr, not24Cnt, reportPath));
        if (failCnt > 0 || mateErr > 0) System.Environment.Exit(3);
    }
}

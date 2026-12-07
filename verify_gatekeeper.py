# -*- coding: utf-8 -*-
import json
import os
import shutil
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET
import zipfile

ROOT = os.path.dirname(os.path.abspath(__file__))
EXE = os.path.join(ROOT, "dist", "PigeonRingGenerator.exe")
BAK_KLIPS = os.path.join(ROOT, "Templates", "BOS_KLIPS_9MM.3mf.bak")
BAK_MARKA = os.path.join(ROOT, "Templates", "MARKA_TIPI.3mf.bak")
ORCA = r"C:\Program Files\Snapmaker_Orca\snapmaker-orca.exe"

BANNED_PROCESS_KEYS = {
    "nozzle_temperature", "nozzle_temperature_initial_layer", "hot_plate_temp",
    "textured_plate_temp", "machine_start_gcode", "retraction_length",
    "fan_max_speed", "wipe", "z_hop", "bed_exclude_area", "chamber_temperature"
}

TMP = tempfile.mkdtemp(prefix="gatekeeper_v3_")
print("Test workspace:", TMP)
OV_FILE = os.path.join(ROOT, "dist", "Ayarlar", "color_temp_overrides.txt")
OV_BACKUP = None
if os.path.exists(OV_FILE):
    with open(OV_FILE, "r", encoding="utf-8") as _f:
        OV_BACKUP = _f.read()
os.makedirs(os.path.dirname(OV_FILE), exist_ok=True)
with open(OV_FILE, "w", encoding="utf-8") as _f:
    _f.write("")

def run_cli(args):
    cmd = [EXE, "--cli"] + args
    return subprocess.run(cmd, capture_output=True, text=True, encoding="utf-8", errors="replace", timeout=120)

def inspect_3mf(path, exp_plates, exp_colors_list, exp_h_mm, exp_mat, exp_single_text=False, exp_cross_dual=None, exp_seq_dual_text=None):
    assert os.path.exists(path), f"Eksik 3mf: {path}"
    exp_n = len(exp_colors_list)
    with zipfile.ZipFile(path, "r") as z:
        names = z.namelist()
        proj = json.loads(z.read("Metadata/project_settings.config").decode("utf-8-sig"))
        proc = json.loads(z.read("Metadata/process_settings_1.config").decode("utf-8-sig"))
        ms = ET.fromstring(z.read("Metadata/model_settings.config").decode("utf-8-sig"))
        m3d = ET.fromstring(z.read("3D/3dmodel.model").decode("utf-8-sig"))

        bad_proc = [k for k in BANNED_PROCESS_KEYS if k in proc]
        assert not bad_proc, f"process_settings_1.config yasakli anahtarlar iceriyor: {bad_proc}"
        assert proc.get("wall_generator") == "classic"
        assert proc.get("detect_thin_wall") == "0"
        assert proc.get("from") == "project"

        cols = proj.get("filament_colour", [])
        assert cols == exp_colors_list, f"Beklenen renk={exp_colors_list}, gercek={cols}"
        assert len(proj.get("filament_settings_id", [])) == exp_n
        assert len(proj.get("nozzle_temperature", [])) == exp_n
        assert len(proj.get("filament_retraction_length", [])) == exp_n
        assert len(proj.get("flush_volumes_matrix", [])) == exp_n * exp_n
        assert proj.get("hot_plate_temp") == proj.get("textured_plate_temp")
        assert proj.get("hot_plate_temp_initial_layer") == proj.get("textured_plate_temp_initial_layer")

        base_name = os.path.basename(path)
        expected_fil_id = f"Generic {exp_mat} (Klips)({base_name})"
        expected_fil_type = "PLA" if exp_mat in ("PLA", "PLA+", "PLA (3 Duvar)") else "PETG"
        if exp_mat in ("PLA+", "PLA (3 Duvar)"):
            assert proc.get("wall_loops") == "3", f"PLA (3 Duvar) wall_loops=3 olmali, gercek={proc.get('wall_loops')}"
            assert proj.get("nozzle_temperature") == ["215"] * exp_n
            assert proj.get("fan_max_speed") == ["65"] * exp_n
        if exp_mat in ("PETG", "PETG HIZLI"):
            assert proc.get("brim_type") == "no_brim", f"PETG brim_type=no_brim olmali, gercek={proc.get('brim_type')}"
            assert proc.get("brim_width") == "0", f"PETG brim_width=0 olmali, gercek={proc.get('brim_width')}"
            assert proc.get("prime_tower_brim_width") == "0", f"PETG prime_tower_brim_width=0 olmali, gercek={proc.get('prime_tower_brim_width')}"
            assert proj.get("prime_tower_brim_width") == "0", f"PETG proj prime_tower_brim_width=0 olmali, gercek={proj.get('prime_tower_brim_width')}"
        if exp_mat == "PETG HIZLI":
            assert proc.get("layer_height") == "0.16", f"PETG HIZLI layer_height=0.16 olmali, gercek={proc.get('layer_height')}"
            assert proc.get("outer_wall_speed") in ("105", ["105"]), f"PETG HIZLI outer_wall_speed=105 olmali, gercek={proc.get('outer_wall_speed')}"
            assert proj.get("nozzle_temperature_initial_layer") == ["240"] * exp_n
            assert proj.get("filament_max_volumetric_speed") == ["15"] * exp_n
        assert proj.get("filament_type") == [expected_fil_type] * exp_n
        for fi in range(1, exp_n + 1):
            fn = f"Metadata/filament_settings_{fi}.config"
            assert fn in names, f"Eksik filament dosyasi: {fn}"
            fcfg = json.loads(z.read(fn).decode("utf-8-sig"))
            assert fcfg.get("from") == "project"
            assert fcfg.get("name") == expected_fil_id
            assert fcfg.get("filament_settings_id") == [expected_fil_id]
            assert fcfg.get("filament_type") == [expected_fil_type]
            assert fcfg.get("hot_plate_temp") == fcfg.get("textured_plate_temp")
        assert f"Metadata/filament_settings_{exp_n + 1}.config" not in names

        plates = ms.findall("plate")
        assert len(plates) == exp_plates, f"Beklenen tabla={exp_plates}, gercek={len(plates)}"

        if exp_single_text:
            for obj in ms.findall("object"):
                for pt in obj.findall("part"):
                    nm = pt.find("metadata[@key='name']")
                    assert nm is None or nm.attrib.get("value") != "text_bot", "4/4.5mm tek satirda text_bot olmamali!"

        if exp_cross_dual:
            exp_bot_ext, exp_top_ext = exp_cross_dual[0], exp_cross_dual[1]
            exp_txt_ext = exp_cross_dual[2] if len(exp_cross_dual) > 2 else None
            obj7 = ms.find("object[@id='7']")
            assert obj7 is not None
            parts = {}
            for pt in obj7.findall("part"):
                pname = pt.find("metadata[@key='name']").attrib["value"]
                pext = int(pt.find("metadata[@key='extruder']").attrib["value"])
                parts[pname] = pext
            assert parts.get("ring_cift_renk") == exp_bot_ext, f"ring_cift_renk={parts}"
            if exp_txt_ext is not None:
                assert parts.get("text_top") == exp_txt_ext, f"text_top E{exp_txt_ext} olmali: {parts}"
                assert parts.get("text_bot") == exp_txt_ext, f"text_bot E{exp_txt_ext} olmali: {parts}"
            else:
                assert parts.get("text_top") == exp_bot_ext, f"text_top alt serit renginde olmali ({exp_bot_ext}): {parts}"
                assert parts.get("text_bot") == exp_top_ext, f"text_bot ust serit renginde olmali ({exp_top_ext}): {parts}"

        if exp_seq_dual_text is not None:
            checked = False
            for obj in ms.findall("object"):
                nm = obj.find("metadata[@key='name']").attrib["value"]
                if nm.endswith("_CiftRenk"):
                    for pt in obj.findall("part"):
                        pn = pt.find("metadata[@key='name']").attrib["value"]
                        if pn.startswith("text_"):
                            pext = int(pt.find("metadata[@key='extruder']").attrib["value"])
                            assert pext == exp_seq_dual_text, f"Sirali cift yazi E{exp_seq_dual_text} olmaliydi, gercek E{pext}"
                            checked = True
            assert checked, "Sirali _CiftRenk yazi parcasi bulunamadi"

        ns = {"m": "http://schemas.microsoft.com/3dmanufacturing/core/2015/02"}
        zs = [float(v.attrib["z"]) for v in m3d.findall(".//m:object[@id='1']//m:vertex", ns)]
        raw_h = max(zs) - min(zs)
        item = m3d.find(".//m:build/m:item", ns)
        tr = [float(x) for x in item.attrib["transform"].split()]
        actual_h = raw_h * tr[8]
        assert abs(actual_h - exp_h_mm) < 0.05, f"Yukseklik hatasi: {actual_h:.3f}"

        print(f"  [ZIP OK] {base_name} | plates={len(plates)} | colors={cols} | h={actual_h:.2f}mm | id={proc.get('print_settings_id')}")

def run_orca_slice(path, exp_plates):
    out_dir = tempfile.mkdtemp(prefix="orca_slice_", dir=TMP)
    r = subprocess.run([ORCA, "--slice", "0", "--outputdir", out_dir, path], capture_output=True, text=True, errors="replace", timeout=180)
    assert r.returncode == 0, f"Snapmaker Orca RC={r.returncode} for {path}\nSTDOUT:\n{r.stdout}\nSTDERR:\n{r.stderr}"
    for pi in range(1, exp_plates + 1):
        gp = os.path.join(out_dir, f"plate_{pi}.gcode")
        assert os.path.exists(gp) and os.path.getsize(gp) > 1000
    print(f"  [ORCA OK] {os.path.basename(path)} -> RC=0 ({exp_plates} plate gcode uretildi)")

try:
    # 1. Isimli 9.00 mm (4 renk: Duz=Siyah/Beyaz, Cift=Sari Alt / Kirmizi Ust / Beyaz Yazi)
    p1 = os.path.join(TMP, "isimli_9mm_cross.3mf")
    run_cli(["--bak", BAK_KLIPS, "--out", p1, "--top", "G.CIVAN", "--bot", "0506 938 19 49",
             "--model-height", "9.00", "--flat-bg", "#18181B", "--flat-text", "#FFFFFF",
             "--dual-bot", "#EAB308", "--dual-top", "#DC2626", "--dual-text", "#FFFFFF", "--mat", "PLA"])
    inspect_3mf(p1, 2, ["#18181B", "#FFFFFF", "#EAB308", "#DC2626"], 9.00, "PLA", exp_cross_dual=(3, 4, 2))
    run_orca_slice(p1, 2)

    # 2. Marka 9.00 mm (4 renk: Duz=Mavi/Beyaz, Cift=Yesil Alt / Kirmizi Ust / Beyaz Yazi)
    p1m = os.path.join(TMP, "marka_9mm_cross.3mf")
    run_cli(["--marka", "--bak", BAK_MARKA, "--out", p1m, "--top", "TK.2026", "--bot", "TR-34-1923",
             "--model-height", "9.00", "--flat-bg", "#2563EB", "--flat-text", "#FFFFFF",
             "--dual-bot", "#16A34A", "--dual-top", "#DC2626", "--dual-text", "#FFFFFF", "--mat", "PLA"])
    inspect_3mf(p1m, 2, ["#2563EB", "#FFFFFF", "#16A34A", "#DC2626"], 9.00, "PLA", exp_cross_dual=(3, 4, 2))
    run_orca_slice(p1m, 2)

    # 3. Sirali 8.00 mm (3 renk: Duz=Siyah/Beyaz, Cift=Kirmizi/Beyaz serit + Siyah yazi)
    p2 = os.path.join(TMP, "sirali_8mm_3c.3mf")
    run_cli(["--seq", "--end", "2", "--bak", BAK_KLIPS, "--out", p2, "--model-height", "8.00",
             "--seq-height", "6.50", "--flat-bg", "#18181B", "--flat-text", "#FFFFFF",
             "--dual-bot", "#DC2626", "--dual-top", "#FFFFFF", "--dual-text", "#18181B", "--mat", "PETG"])
    inspect_3mf(p2, 2, ["#18181B", "#FFFFFF", "#DC2626"], 8.00, "PETG", exp_seq_dual_text=1)
    run_orca_slice(p2, 2)

    # 4. Marka 4.50 mm (Tek tabla, tek ortali yazi)
    p3 = os.path.join(TMP, "marka_45mm_1p.3mf")
    run_cli(["--marka", "--top", "TK.2026", "--bak", BAK_MARKA, "--out", p3, "--model-height", "4.50",
             "--height", "3.20", "--flat-bg", "#18181B", "--flat-text", "#FFFFFF", "--mat", "PLA"])
    inspect_3mf(p3, 1, ["#18181B", "#FFFFFF"], 4.50, "PLA", exp_single_text=True)
    run_orca_slice(p3, 1)

    # 5. Sirali 8.00 mm 5-renk engelleme testi
    p5 = os.path.join(TMP, "sirali_5c_fail.3mf")
    run_cli(["--seq", "--end", "2", "--bak", BAK_KLIPS, "--out", p5, "--model-height", "8.00",
             "--flat-bg", "#2563EB", "--flat-text", "#FFFFFF",
             "--dual-bot", "#EAB308", "--dual-top", "#DC2626", "--dual-text", "#18181B", "--mat", "PLA"])
    assert not os.path.exists(p5), "5 renkli dosya uretilmemeliydi!"
    print("  [5-RENK ENGEL OK] Sirali 5 farkli renk reddedildi ve .3mf uretilmedi.")

    # 6. PLA (3 Duvar) testi: 3 duvar, 215C, %65 fan
    p6 = os.path.join(TMP, "isimli_9mm_plaplus.3mf")
    run_cli(["--bak", BAK_KLIPS, "--out", p6, "--top", "DAYANIKLI", "--bot", "0506 938 19 49",
             "--model-height", "9.00", "--flat-bg", "#18181B", "--flat-text", "#FFFFFF",
             "--dual-bot", "#EAB308", "--dual-top", "#DC2626", "--mat", "PLA (3 Duvar)"])
    inspect_3mf(p6, 2, ["#18181B", "#FFFFFF", "#EAB308", "#DC2626"], 9.00, "PLA (3 Duvar)", exp_cross_dual=(3, 4))
    run_orca_slice(p6, 2)

    # 7. PETG HIZLI testi: 0.16mm, 105mm/s dis duvar, 15mm3/s akis, 240C ilk katman
    p7 = os.path.join(TMP, "isimli_9mm_petg_hizli.3mf")
    run_cli(["--bak", BAK_KLIPS, "--out", p7, "--top", "HIZLI", "--bot", "0506 938 19 49",
             "--model-height", "9.00", "--flat-bg", "#18181B", "--flat-text", "#FFFFFF",
             "--dual-bot", "#EAB308", "--dual-top", "#DC2626", "--mat", "PETG HIZLI", "--speed", "fast"])
    inspect_3mf(p7, 2, ["#18181B", "#FFFFFF", "#EAB308", "#DC2626"], 9.00, "PETG HIZLI", exp_cross_dual=(3, 4))
    run_orca_slice(p7, 2)

    print("\nTUM GATEKEEPER + SNAPMAKER ORCA --slice 0 TESTLERI BASARIYLA GECTI!")
finally:
    if OV_BACKUP is not None:
        os.makedirs(os.path.dirname(OV_FILE), exist_ok=True)
        with open(OV_FILE, "w", encoding="utf-8") as _f:
            _f.write(OV_BACKUP)
    shutil.rmtree(TMP, ignore_errors=True)

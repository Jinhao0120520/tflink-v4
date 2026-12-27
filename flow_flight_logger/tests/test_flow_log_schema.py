"""Check the existing log prefix and every emitted CSV field without an ESP32."""
import ast
import re
from pathlib import Path


def string_literals(section):
    return "".join(ast.literal_eval(x) for x in re.findall(r'"[^"]*"', section)).rstrip("\n")


source = (Path(__file__).resolve().parents[1] / "src" / "main.cpp").read_text(encoding="utf-8")
header = re.search(r'const char\* header =\s*((?:"[^"]*"\s*)+);', source)
row = re.search(r'line, sizeof\(line\),\s*((?:"[^"]*"\s*)+),', source)
columns = string_literals(header.group(1)).split(",")
formats = string_literals(row.group(1)).split(",")
legacy = ("t_ms,armed,mode,fx_rads,fy_rads,qual,feat,inl,sent,roll_d,pitch_d,yaw_d,"
          "rot_rads,vis_yaw_d,uwb_fix,uwb_x_cm,uwb_y_cm,uwb_z_cm,uwb_rms,rA,rB,rC,rD").split(",")
extra = ["pressure_hpa", "pressure_fc_boot_ms", "pressure_rx_age_ms", "pressure_fresh",
         "uwb_session_id", "uwb_used_mask"]
assert columns == legacy + extra
assert len(formats) == len(columns) and all(f.startswith("%") and f.count("%") == 1 for f in formats)
assert formats[-6:] == ["%s", "%s", "%s", "%u", "%lu", "%u"]
diagnostic = source.split("static float diagnosticAnchorRange(", 1)[1].split("static void printStatusJson()", 1)[0]
assert "g_fieldSession.diagnosticRange(g_uwbSnap.ranges_cm[anchor], g_uwbSnap.range_ms[anchor]," in diagnostic
status = source.split("static void printStatusJson() {", 1)[1].split("static void handleUsbCommands()", 1)[0]
assert "diagnosticAnchorRange(i, now, fieldSession)" in status
assert "const bool fixFresh = fieldSession && g_uwbFix.valid" in status
writer = source.split("void loop()", 1)[1].split("handleUsbCommands();", 1)[1]
writer = writer.split("const uint32_t logNow = millis();", 1)[1]
assert "diagnosticAnchorRange(i, logNow, fieldSession)" in writer and 'g_pressure.format(logNow, ""' in writer
assert "const bool fixFresh = fieldSession && g_uwbFix.valid" in writer
assert "static_cast<unsigned long>(logNow), g_fcArmed" in writer
print(f"{len(legacy)} legacy columns and {len(extra)} observation columns match their row format")

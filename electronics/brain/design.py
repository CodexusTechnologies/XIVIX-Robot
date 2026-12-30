"""XIVIX Brain board: single source for schematic, PCB netlist and BOM.
P(ref, symbol, footprint, value, mpn, side, {pin: net}, usd). Unlisted pins become no-connects."""
PARTS = {}
BLOCK = ""
def P(ref, sym, fp, val, mpn, side, pins, usd=0.01, note=""):
    assert ref not in PARTS, ref
    PARTS[ref] = dict(block=BLOCK, sym=sym, fp=fp, val=val, mpn=mpn, side=side, pins={str(k): v for k, v in pins.items()}, usd=usd, note=note)
_n = dict(R=0, C=0)
R4, C4, C6, C8, C12 = "Resistor_SMD:R_0402_1005Metric", "Capacitor_SMD:C_0402_1005Metric", "Capacitor_SMD:C_0603_1608Metric", "Capacitor_SMD:C_0805_2012Metric", "Capacitor_SMD:C_1210_3225Metric"
def R(val, a, b, side="F", near=None, fp=R4, mpn=""):
    _n["R"] += 1; r = f"R{_n['R']}"; P(r, "Device:R", fp, val, mpn or f"0402 {val} 1%", side, {1: a, 2: b}); PARTS[r]["near"] = near; return r
def C(val, a, b="GND", side="F", near=None, fp=C4, mpn="", usd=.01):
    _n["C"] += 1; r = f"C{_n['C']}"; P(r, "Device:C", fp, val, mpn or f"{fp.split(':')[1][:6]} {val} X7R", side, {1: a, 2: b}, usd); PARTS[r]["near"] = near; return r

BLOCK = "Battery input, reverse protection, e-stop switch"
P("J1", "Connector_Generic:Conn_01x02", "Connector_AMASS:AMASS_XT30UPB-M_1x02_P5.0mm_Vertical", "3S BATTERY", "XT30UPB-M", "B", {1: "GND", 2: "VBAT_IN"}, .35)
P("F1", "Device:Fuse", "Fuse:Fuse_Littelfuse-NANO2-451_453", "15A", "0451015.MRL", "B", {1: "VBAT_IN", 2: "VBAT_F"}, .70)
PM = {1: None, 2: None, 3: None, 4: None, 5: None}
P("Q1", "Transistor_FET:DMP3013SFV", "Package_SON:Diodes_PowerDI3333-8", "DMP3013SFV", "DMP3013SFV-7", "B", {1: "VBATP", 2: "VBATP", 3: "VBATP", 4: "RP_G", 5: "VBAT_F"}, .45, "reverse polarity")
R("100k", "RP_G", "GND", "B", "Q1.4")
P("D1", "Device:D_TVS", "Diode_SMD:D_SMA", "SMAJ15CA", "SMAJ15CA", "B", {1: "VBATP", 2: "GND"}, .12)
P("R90", "Device:R_Shunt", "Resistor_SMD:R_Shunt_Vishay_WSK2512_6332Metric_T1.19mm", "5m 1%", "WSK25125L000FEA", "B", {1: "VBATP", 2: "VBATP", 3: "VSW", 4: "VSW"}, .60) if False else None
P("RS1", "Device:R", "Resistor_SMD:R_2512_6332Metric", "5m 1% 2W", "WSL25125L000FEA", "B", {1: "VBATP", 2: "VSENSE"}, .45, "battery current shunt")
P("Q2", "Transistor_FET:DMP3013SFV", "Package_SON:Diodes_PowerDI3333-8", "DMP3013SFV", "DMP3013SFV-7", "B", {1: "VSENSE", 2: "VSENSE", 3: "VSENSE", 4: "ES_G", 5: "VMOT"}, .45, "hardware e-stop switch")
R("10k", "VSENSE", "ES_G", "B", "Q2.4"); R("1k", "ES_G", "ES_D", "B", "Q2.4")
# series NMOS pair: the button loop AND the STM32 must both agree before actuators get power
N2 = "Package_TO_SOT_SMD:SOT-23"
P("Q3", "Transistor_FET:2N7002", N2, "2N7002", "2N7002-7-F", "B", {1: "ESTOP_OK", 2: "ES_M", 3: "ES_D"}, .03)
P("Q4", "Transistor_FET:2N7002", N2, "2N7002", "2N7002-7-F", "B", {1: "MOTOR_EN", 2: "GND", 3: "ES_M"}, .03)
R("10k", "ESTOP_OK", "GND", "B", "Q3.1"); R("100k", "MOTOR_EN", "GND", "B", "Q4.1"); C("10n", "ESTOP_OK", "GND", "B", "Q3.1")
P("J2", "Connector_Generic:Conn_01x02", "Connector_JST:JST_PH_B2B-PH-K_1x02_P2.00mm_Vertical", "E-STOP (NC)", "B2B-PH-K-S", "F", {1: "ESTOP_LOOP", 2: "ESTOP_OK"}, .10)
R("100R", "+3V3", "ESTOP_LOOP", "F", "J2.1")
# rail discharge: turns on as soon as the switch gate returns to the battery voltage
P("Q5", "Transistor_FET:2N7002", N2, "2N7002", "2N7002-7-F", "B", {1: "DIS_G", 2: "GND", 3: "DIS_A"}, .03)
P("Q6", "Transistor_FET:2N7002", N2, "2N7002", "2N7002-7-F", "B", {1: "DIS_G", 2: "GND", 3: "DIS_B"}, .03)
R("100k", "ES_G", "DIS_G", "B", "Q5.1"); R("220k", "DIS_G", "GND", "B", "Q5.1")
R("22R 0.5W", "SERVO_A", "DIS_A", "B", "Q5.3", "Resistor_SMD:R_0805_2012Metric", "CRCW080522R0JNEAHP"); R("22R 0.5W", "SERVO_B", "DIS_B", "B", "Q6.3", "Resistor_SMD:R_0805_2012Metric", "CRCW080522R0JNEAHP")
BLOCK = "Servo rails: 2 x 5 V / 8 A"
for k, u, l, f in (("A", "U1", "L1", "RS2"), ("B", "U2", "L2", "RS3")):
    sw, fb = f"SW_{k}", f"FB_{k}"
    P(u, "Regulator_Switching:TPS568215RNN", "Package_DFN_QFN:Texas_RNN0018A", "TPS568215", "TPS568215RNNR", "B",
      {1: f"BST_{k}", 2: "VMOT", 3: "GND", 4: "GND", 5: "GND", 6: sw, 7: sw, 8: "GND", 9: "GND", 10: "GND", 11: "VMOT", 12: "GND", 13: fb, 14: f"SS_{k}", 15: f"EN_{k}", 16: f"PG_{k}", 17: f"VREG_{k}", 18: f"MODE_{k}"}, 2.10)
    P(l, "Device:L", "Inductor_SMD:L_7.3x7.3_H3.5", "2.2uH 12A", "SRP7028A-2R2M", "B", {1: sw, 2: f"RAIL_{k}"}, .55)
    PARTS[l]["fp"] = "Inductor_SMD:L_Bourns_SRP7028A_7.3x6.6mm"
    P(f, "Device:R", "Resistor_SMD:R_2512_6332Metric", "5m 1% 2W", "WSL25125L000FEA", "B", {1: f"RAIL_{k}", 2: f"SERVO_{k}"}, .45, f"rail {k} current shunt")
    C("100n 25V", f"BST_{k}", sw, "B", f"{u}.1")
    C("22u 25V", "VMOT", "GND", "B", f"{u}.2", C12, "CL32B226KAJNNNE", .15); C("22u 25V", "VMOT", "GND", "B", f"{u}.11", C12, "CL32B226KAJNNNE", .15)
    C("100n 25V", "VMOT", "GND", "B", f"{u}.2"); C("100n 25V", "VMOT", "GND", "B", f"{u}.11")
    C("4.7u 10V", f"VREG_{k}", "GND", "B", f"{u}.17", C6); C("22n", f"SS_{k}", "GND", "B", f"{u}.14")
    R("22k", f"RAIL_{k}", fb, "B", f"{u}.13"); R("3k", fb, "GND", "B", f"{u}.13")
    R("5.1k", "VMOT", f"EN_{k}", "B", f"{u}.15"); R("1k", f"EN_{k}", "GND", "B", f"{u}.15")
    R("200k", f"VREG_{k}", f"MODE_{k}", "B", f"{u}.18"); R("10k", f"MODE_{k}", "GND", "B", f"{u}.18")
    for _ in range(3): C("47u 10V", f"RAIL_{k}", "GND", "B", f"{l}.2", C12, "CL32A476KPJNNNE", .18)
    C("100u 10V", f"SERVO_{k}", "GND", "B", f"{f}.2", C12, "GRM32ER61A107ME20L", .45)
R("100k", "PG_A", "+3V3", "B", "U1.16"); R("100k", "PG_B", "+3V3", "B", "U2.16")
BLOCK = "Logic supplies: work from battery or USB"
P("D2", "Device:D_Schottky", "Diode_SMD:D_SMA", "SS34", "SS34", "B", {1: "VLOG", 2: "VBATP"}, .06); P("D3", "Device:D_Schottky", "Diode_SMD:D_SMA", "SS34", "SS34", "B", {1: "VLOG", 2: "VBUS"}, .06)
for u, val, sw, bst, out, l, xs in (("U3", "AP63205WU", "SW_5", "BST_5", "+5V", "L3", "4.7uH"), ("U4", "AP63203WU", "SW_3", "BST_3", "+3V3", "L4", "3.9uH")):
    P(u, f"Regulator_Switching:{val}", "Package_TO_SOT_SMD:TSOT-23-6", val, val + "-7", "B", {1: out, 2: "VLOG", 3: "VLOG", 4: "GND", 5: sw, 6: bst}, .40)
    P(l, "Device:L", "Inductor_SMD:L_Changjiang_FNR4030S", xs + " 2.5A", "FNR4030S" + ("4R7" if l == "L3" else "3R9"), "B", {1: sw, 2: out}, .10)
    C("10u 25V", "VLOG", "GND", "B", f"{u}.3", C8, "CL21A106KAYNNNE", .04); C("100n 25V", bst, sw, "B", f"{u}.6")
    C("22u 10V", out, "GND", "B", f"{l}.2", C8, "CL21A226KPQNNNE", .04); C("22u 10V", out, "GND", "B", f"{l}.2", C8, "CL21A226KPQNNNE", .04)
BLOCK = "Power monitors"
for u, a0, a1, p, n in (("U5", "GND", "GND", "VBATP", "VSENSE"), ("U6", "+3V3", "GND", "RAIL_A", "SERVO_A"), ("U7", "GND", "+3V3", "RAIL_B", "SERVO_B")):
    P(u, "Sensor_Energy:INA226", "Package_SO:VSSOP-10_3x3mm_P0.5mm", "INA226", "INA226AIDGSR", "B", {1: a1, 2: a0, 3: "PWR_ALERT", 4: "SDA", 5: "SCL", 6: "+3V3", 7: "GND", 8: n, 9: n, 10: p}, 1.20)
    C("100n", "+3V3", "GND", "B", f"{u}.6")
R("10k", "+3V3", "PWR_ALERT", "B", "U5.3")
BLOCK = "STM32F446RE: real-time control"
S = {1: "+3V3", 5: "HSE_IN", 6: "HSE_OUT", 7: "NRST", 12: "GND", 13: "+3V3", 18: "GND", 19: "+3V3", 30: "VCAP", 31: "GND", 32: "+3V3", 47: "GND", 48: "+3V3", 63: "GND", 64: "+3V3", 60: "BOOT0",
     14: "FSR_L1", 15: "FSR_L2", 16: "FSR_L3", 17: "FSR_L4", 20: "FSR_R1", 21: "FSR_R2", 22: "FSR_R3", 23: "FSR_R4", 8: "VBAT_SNS", 9: "NTC", 10: "ESTOP_OK", 11: "MOTOR_EN",
     24: "PG_A", 25: "PG_B", 26: "PWR_ALERT", 27: "CAN_STB", 2: "LED_STM", 33: "IMU_CS", 34: "IMU_SCK", 35: "IMU_MISO", 36: "IMU_MOSI", 29: "IMU_INT",
     37: "BUSB_TX", 38: "BUSB_RX", 39: "BUSB_DIR", 41: "BUSA_DIR", 42: "BUSA_TX", 43: "BUSA_RX", 46: "SWDIO", 49: "SWCLK", 55: "SWO", 51: "LINK_S2E", 52: "LINK_E2S", 58: "SCL", 59: "SDA", 61: "CAN_RX", 62: "CAN_TX"}
P("U8", "MCU_ST_STM32F4:STM32F446RETx", "Package_QFP:LQFP-64_10x10mm_P0.5mm", "STM32F446RET6", "STM32F446RET6", "F", S, 5.20)
for p in (1, 13, 19, 32, 48, 64): C("100n", "+3V3", "GND", "F", f"U8.{p}")
C("4.7u", "+3V3", "GND", "F", "U8.32", C6); C("2.2u", "VCAP", "GND", "F", "U8.30", C6); C("100n", "NRST", "GND", "F", "U8.7"); R("10k", "BOOT0", "GND", "F", "U8.60")
P("Y1", "Device:Crystal_GND24", "Crystal:Crystal_SMD_3225-4Pin_3.2x2.5mm", "8MHz 10pF", "X322508MOB4SI", "F", {1: "HSE_IN", 2: "GND", 3: "HSE_OUT", 4: "GND"}, .12)
C("12p", "HSE_IN", "GND", "F", "Y1.1"); C("12p", "HSE_OUT", "GND", "F", "Y1.3")
SH = lambda n: f"Connector_JST:JST_SH_SM{n:02d}B-SRSS-TB_1x{n:02d}-1MP_P1.00mm_Horizontal"
P("J3", "Connector_Generic:Conn_01x06", SH(6), "SWD", "SM06B-SRSS-TB", "F", {1: "+3V3", 2: "SWDIO", 3: "SWCLK", 4: "SWO", 5: "NRST", 6: "GND"}, .15)
P("U9", "Sensor_Motion:LSM6DS3", "Package_LGA:LGA-14_3x2.5mm_P0.5mm_LayoutBorder3x4y", "LSM6DS3TR-C", "LSM6DS3TR-C", "F", {1: "IMU_MISO", 2: "GND", 3: "GND", 4: "IMU_INT", 5: "+3V3", 6: "GND", 7: "GND", 8: "+3V3", 12: "IMU_CS", 13: "IMU_SCK", 14: "IMU_MOSI"}, 1.60)
C("100n", "+3V3", "GND", "F", "U9.8"); C("100n", "+3V3", "GND", "F", "U9.5")
# servo buses: half-duplex TTL, DYNAMIXEL protocol 2.0
for k, u in (("A", "U10"), ("B", "U11")):
    P(u, "74xGxx:74LVC2G241", "Package_SO:VSSOP-8_2.3x2mm_P0.5mm", "74LVC2G241DCU", "SN74LVC2G241DCUR", "F", {1: f"BUS{k}_DIR", 2: f"BUS{k}_D", 3: f"BUS{k}_D", 4: "GND", 5: f"BUS{k}_TX", 6: f"BUS{k}_RX", 7: f"BUS{k}_DIR", 8: "+3V3"}, .30)
    C("100n", "+3V3", "GND", "F", f"{u}.8"); R("10k", "+3V3", f"BUS{k}_D", "F", f"{u}.3"); R("10k", f"BUS{k}_DIR", "GND", "F", f"{u}.1"); R("10k", "+3V3", f"BUS{k}_RX", "F", f"{u}.6")
for j, k, name in (("J4", "A", "LEFT LEG"), ("J5", "A", "RIGHT LEG"), ("J6", "B", "LEFT ARM"), ("J7", "B", "RIGHT ARM"), ("J8", "B", "HEAD")):
    P(j, "Connector_Generic:Conn_01x03", "Connector_JST:JST_EH_B3B-EH-A_1x03_P2.50mm_Vertical", name, "B3B-EH-A", "F", {1: "GND", 2: f"SERVO_{k}", 3: f"BUS{k}_D"}, .06)
P("U12", "Interface_CAN_LIN:SN65HVD230", "Package_SO:SOIC-8_3.9x4.9mm_P1.27mm", "SN65HVD230", "SN65HVD230DR", "F", {1: "CAN_TX", 2: "GND", 3: "+3V3", 4: "CAN_RX", 6: "CANL", 7: "CANH", 8: "CAN_STB"}, .90)
C("100n", "+3V3", "GND", "F", "U12.3"); R("10k", "CAN_STB", "GND", "F", "U12.8"); R("120R", "CANH", "CAN_T", "F", "U12.7", "Resistor_SMD:R_0603_1608Metric")
P("JP1", "Jumper:SolderJumper_2_Open", "Jumper:SolderJumper-2_P1.3mm_Open_RoundedPad1.0x1.5mm", "CAN TERM", "", "F", {1: "CAN_T", 2: "CANL"}, 0)
P("J9", "Connector_Generic:Conn_01x04", SH(4), "CAN", "SM04B-SRSS-TB", "F", {1: "+5V", 2: "CANH", 3: "CANL", 4: "GND"}, .12)
for j, s in (("J10", "L"), ("J11", "R")):
    P(j, "Connector_Generic:Conn_01x06", SH(6), f"FOOT {s}", "SM06B-SRSS-TB", "F", {1: "+3V3", **{i + 1: f"FSR_{s}{i}" for i in range(1, 5)}, 6: "GND"}, .15)
    for i in range(1, 5): R("10k", f"FSR_{s}{i}", "GND", "F", f"{j}.{i+1}"); C("10n", f"FSR_{s}{i}", "GND", "F", f"{j}.{i+1}")
R("100k", "VBATP", "VBAT_SNS", "B", "U5.10"); R("22k", "VBAT_SNS", "GND", "B", "U5.10"); C("100n", "VBAT_SNS", "GND", "F", "U8.8")
P("TH1", "Device:Thermistor_NTC", "Resistor_SMD:R_0402_1005Metric", "10k B3380", "NCP15XH103F03RC", "B", {1: "NTC", 2: "GND"}, .05); R("10k", "+3V3", "NTC", "B", "TH1.1")
P("J12", "Connector_Generic:Conn_01x04", SH(4), "I2C / ToF", "SM04B-SRSS-TB", "F", {1: "GND", 2: "+3V3", 3: "SDA", 4: "SCL"}, .12); R("4.7k", "+3V3", "SDA", "F", "J12.3"); R("4.7k", "+3V3", "SCL", "F", "J12.4")
BLOCK = "ESP32-S3: connectivity, camera, voice"
E_ = {1: "GND", 2: "+3V3", 3: "ESP_EN", 40: "GND", 41: "GND", 8: "CAM_XCLK", 4: "CAM_SDA", 5: "CAM_SCL", 9: "CAM_Y9", 10: "CAM_Y8", 11: "CAM_Y7", 20: "CAM_Y6", 18: "CAM_Y5", 12: "CAM_Y4", 17: "CAM_Y3", 19: "CAM_Y2",
      6: "CAM_VS", 7: "CAM_HS", 21: "CAM_PCLK", 13: "USB_DN", 14: "USB_DP", 24: "LINK_E2S", 25: "LINK_S2E", 22: "BOOT0_DRV", 23: "NRST", 34: "I2S_BCLK", 35: "I2S_WS", 38: "MIC_SD", 39: "AMP_DIN", 33: "AMP_SD", 31: "LED_DATA", 32: "LED_ESP", 27: "ESP_BOOT", 36: "UART0_RX", 37: "UART0_TX"}
P("U13", "RF_Module:ESP32-S3-WROOM-1", "RF_Module:ESP32-S3-WROOM-1", "ESP32-S3-WROOM-1-N16R8", "ESP32-S3-WROOM-1-N16R8", "F", E_, 4.80)
C("22u", "+3V3", "GND", "F", "U13.2", C8, "CL21A226KPQNNNE"); C("100n", "+3V3", "GND", "F", "U13.2"); R("10k", "+3V3", "ESP_EN", "F", "U13.3"); C("1u", "ESP_EN", "GND", "F", "U13.3"); R("1k", "BOOT0_DRV", "BOOT0", "F", "U8.60")
P("SW1", "Switch:SW_Push", "Button_Switch_SMD:SW_SPST_B3U-1000P", "BOOT", "B3U-1000P", "F", {1: "ESP_BOOT", 2: "GND"}, .25); P("SW2", "Switch:SW_Push", "Button_Switch_SMD:SW_SPST_B3U-1000P", "RESET", "B3U-1000P", "F", {1: "ESP_EN", 2: "GND"}, .25)
P("J13", "Connector:USB_C_Receptacle_USB2.0_16P", "Connector_USB:USB_C_Receptacle_HRO_TYPE-C-31-M-12", "USB-C", "TYPE-C-31-M-12", "F", {"A1": "GND", "A12": "GND", "B1": "GND", "B12": "GND", "A4": "VBUS", "A9": "VBUS", "B4": "VBUS", "B9": "VBUS", "A5": "CC1", "B5": "CC2", "A6": "USB_P", "B6": "USB_P", "A7": "USB_N", "B7": "USB_N", "S1": "GND"}, .18)
R("5.1k", "CC1", "GND", "F", "J13.A5"); R("5.1k", "CC2", "GND", "F", "J13.B5")
P("U14", "Power_Protection:USBLC6-2SC6", "Package_TO_SOT_SMD:SOT-23-6", "USBLC6-2SC6", "USBLC6-2SC6", "F", {1: "USB_P", 2: "GND", 3: "USB_N", 4: "USB_DN", 5: "VBUS", 6: "USB_DP"}, .15)
FPC = {2: "GND", 3: "CAM_SDA", 4: "+2V8", 5: "CAM_SCL", 6: "CAM_RST", 7: "CAM_VS", 8: "GND", 9: "CAM_HS", 10: "+1V2", 11: "+2V8", 12: "CAM_Y9", 13: "CAM_XCLK", 14: "CAM_Y8", 15: "GND", 16: "CAM_Y7", 17: "CAM_PCLK", 18: "CAM_Y6", 19: "CAM_Y2", 20: "CAM_Y5", 21: "CAM_Y3", 22: "CAM_Y4"}
P("J14", "Connector_Generic:Conn_01x24", "Connector_FFC-FPC:Hirose_FH12-24S-0.5SH_1x24-1MP_P0.50mm_Horizontal", "CAMERA OV2640", "FH12-24S-0.5SH(55)", "F", FPC, .60)
R("10k", "+2V8", "CAM_RST", "F", "J14.6"); R("4.7k", "+2V8", "CAM_SDA", "F", "J14.3"); R("4.7k", "+2V8", "CAM_SCL", "F", "J14.5"); C("100n", "CAM_RST", "GND", "F", "J14.6")
for u, v, o in (("U15", "XC6206P282MR", "+2V8"), ("U16", "XC6206P122MR", "+1V2")):
    P(u, "Regulator_Linear:XC6206PxxxMR", "Package_TO_SOT_SMD:SOT-23", v, v, "F", {1: "GND", 2: o, 3: "+3V3"}, .08); C("1u", "+3V3", "GND", "F", f"{u}.3"); C("1u", o, "GND", "F", f"{u}.2")
P("MK1", "Sensor_Audio:ICS-43434", "Sensor_Audio:InvenSense_ICS-43434-6_3.5x2.65mm", "ICS-43434", "ICS-43434", "F", {1: "I2S_WS", 2: "GND", 3: "GND", 4: "I2S_BCLK", 5: "+3V3", 6: "MIC_SD"}, 2.20); C("100n", "+3V3", "GND", "F", "MK1.5"); R("100k", "MIC_SD", "GND", "F", "MK1.6")
P("U17", "Audio:MAX98357A", "Package_DFN_QFN:TQFN-16-1EP_3x3mm_P0.5mm_EP1.23x1.23mm", "MAX98357A", "MAX98357AETE+T", "F", {1: "AMP_DIN", 3: "GND", 4: "AMP_SD", 7: "+5V", 8: "+5V", 9: "SPK_P", 10: "SPK_N", 11: "GND", 14: "I2S_WS", 15: "GND", 16: "I2S_BCLK", 17: "GND"}, 1.90)
C("10u", "+5V", "GND", "F", "U17.7", C6); C("100n", "+5V", "GND", "F", "U17.8"); R("100k", "AMP_SD", "GND", "F", "U17.4")
P("J15", "Connector_Generic:Conn_01x02", SH(2), "SPEAKER", "SM02B-SRSS-TB", "B", {1: "SPK_P", 2: "SPK_N"}, .10)
P("J16", "Connector_Generic:Conn_01x03", SH(3), "LED STRIP", "SM03B-SRSS-TB", "B", {1: "+5V", 2: "LED_OUT", 3: "GND"}, .11); R("330R", "LED_DATA", "LED_OUT", "B", "J16.2")
for d, net, a in (("D4", "LED_STM", "STM"), ("D5", "LED_ESP", "ESP")):
    P(d, "Device:LED", "LED_SMD:LED_0603_1608Metric", a, "19-217/BHC", "F", {1: f"{net}_K", 2: "+3V3"}, .02); R("1k", f"{net}_K", net, "F", f"{d}.1")
P("J17", "Connector_Generic:Conn_01x03", SH(3), "UART0 LOG", "SM03B-SRSS-TB", "B", {1: "UART0_TX", 2: "UART0_RX", 3: "GND"}, .11)
for i in (1, 2, 3, 4): P(f"H{i}", "Mechanical:MountingHole_Pad", "MountingHole:MountingHole_2.2mm_M2_DIN965_Pad", "M2", "", "F", {1: "GND"}, 0)
PARTS.pop("R90", None)
if __name__ == "__main__":
    nets = {}
    for r, p in PARTS.items():
        for k, n in p["pins"].items(): nets.setdefault(n, []).append(f"{r}.{k}")
    print(len(PARTS), "parts", len(nets), "nets"); print({n: v for n, v in nets.items() if len(v) < 2})

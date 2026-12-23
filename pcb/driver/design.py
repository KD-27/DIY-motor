"""The motor's driver and encoder board: what is on it and how it is connected.

    python pcb/driver/design.py
    bash pcb/tools/erc.sh driver

The base around the board can reach about 100 C, so parts are rated to 125 C. Sizes are checked in sizing.py. Pin numbers come from the datasheets listed in README.md.
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "tools"))
from schematic import Board  # noqa: E402

b = Board(HERE, "driver", "DIY Motor: driver and encoder board", "A2")
b.notes = ["24 V supply, 28 V at most. Braking hard sends power back to the supply, so the firmware must limit it.",
           "The encoder U3 sits exactly on the shaft axis, on the side facing the motor.",
           "There is no protection against connecting the supply backwards."]

b.columns = [["24 V input and storage", "Transistor driver with current amplifiers and 3.3 V supply", "Phase A", "Phase B", "Phase C"],
             ["Processor", "Encoder", "CAN bus plug", "Temperature", "Programming pads and screw holes"]]

b.symbol("DRV8323RS", "6 VM power_in, 7 VDRAIN input, 47 VIN power_in, 48 nSHDN input, 45 SW output, 44 CB passive, 1 FB input, 4 CPH passive, 3 CPL passive, 5 VCP passive, 36 DVDD power_out, 26 VREF power_in, "
         "33 ENABLE input, 34 CAL input, 28 nFAULT open_collector, 32 nSCS input, 31 SCLK input, 30 SDI input, 29 SDO open_collector, 46 NC no_connect, 35 AGND power_in, 43 BGND power_in, 27 DGND power_in, 2 PGND power_in, 49 PAD power_in",
         "37 INHA input, 38 INLA input, 39 INHB input, 40 INLB input, 41 INHC input, 42 INLC input, 8 GHA output, 9 SHA passive, 10 GLA output, 11 SPA input, 12 SNA input, 17 GHB output, 16 SHB passive, 15 GLB output, 14 SPB input, 13 SNB input, "
         "18 GHC output, 19 SHC passive, 20 GLC output, 21 SPC input, 22 SNC input, 25 SOA output, 24 SOB output, 23 SOC output")
b.symbol("CSD18543Q3A", "4 G input", "5 D passive, 1 S passive, 2 S2 passive, 3 S3 passive")
b.symbol("PESD2CAN", "1 IO1 passive, 2 IO2 passive", "3 GND passive")

WIRE = "MountingHole:MountingHole_2.2mm_M2_Pad_TopBottom"      # a ring terminal under an M2 screw, so the board swaps without soldering
R5, C5, C8, C12, C1210 = "Resistor_SMD:R_0402_1005Metric", "0402_1005Metric", "0805_2012Metric", "1206_3216Metric", "1210_3225Metric"

# --- Supply input ---------------------------------------------------------
g = "24 V input and storage"
b.add("J1", "Connector_Generic:Conn_01x01", WIRE, "24 V +", {"1": "VBUS"}, "", g)
b.add("J2", "Connector_Generic:Conn_01x01", WIRE, "24 V -", {"1": "GND"}, "", g)
b.add("D1", "Device:D_TVS", "Diode_SMD:D_SMB", "SMBJ28A", {"1": "VBUS", "2": "GND"}, "", g, "SMBJ28A")
for i in (1, 2, 3):
    b.add("C%d" % i, "Device:C_Polarized", "Capacitor_SMD:CP_Elec_6.3x5.8", "47uF 35V hybrid", {"1": "VBUS", "2": "GND"}, "", g, "EEHZC1V470P")
for i in range(4, 12):
    b.c("C%d" % i, "10uF 50V X7R", "VBUS", "GND", "", g, C1210)
b.c("C37", "10uF 50V X7R", "VBUS", "GND", "", g, C1210)                  # three ceramics for each phase
b.r("R1", "100k 1%", "VBUS", "VBUS_SENSE", "", g)
b.r("R2", "10k 1%", "VBUS_SENSE", "GND", "", g)
b.c("C12", "100nF 16V", "VBUS_SENSE", "GND", "", g)

# --- Driver chip and its 3.3 V supply -------------------------------------
g = "Transistor driver with current amplifiers and 3.3 V supply"
b.add("U1", "own:DRV8323RS", "Package_DFN_QFN:Texas_RGZ0048A_VQFN-48-1EP_7x7mm_P0.5mm_EP5.15x5.15mm", "DRV8323RS", {
    "VM": "VBUS", "VDRAIN": "VBUS", "VIN": "VBUS", "nSHDN": "SHDN", "SW": "SW", "CB": "CB", "FB": "FB", "CPH": "CPH", "CPL": "CPL", "VCP": "VCP", "DVDD": "DVDD", "VREF": "3V3A",
    "ENABLE": "DRV_EN", "CAL": "GND", "nFAULT": "FAULT", "nSCS": "DRV_CS", "SCLK": "DRV_SCK", "SDI": "DRV_MOSI", "SDO": "DRV_MISO", "NC": None, "AGND": "GND", "BGND": "GND", "DGND": "GND", "PGND": "GND", "PAD": "GND",
    **{"IN%s%s" % (s, p): "IN%s%s" % (s, p) for s in "HL" for p in "ABC"}, **{"G%s%s" % (s, p): "G%s%s" % (s, p) for s in "HL" for p in "ABC"},
    **{"SH" + p: "PH_" + p for p in "ABC"}, **{"SP" + p: "SP" + p for p in "ABC"}, **{"SN" + p: "SN" + p for p in "ABC"}, **{"SO" + p: "SO" + p for p in "ABC"}}, "", g, "DRV8323RSRGZR")
b.c("C13", "100nF 50V X7R", "VBUS", "GND", "", g)
b.c("C14", "1uF 25V X7R", "VCP", "VBUS", "", g, "0603_1608Metric")
b.c("C15", "47nF 50V X7R", "CPH", "CPL", "", g)
b.c("C16", "1uF 16V X7R", "DVDD", "GND", "", g, "0603_1608Metric")
b.c("C17", "100nF 16V", "3V3A", "GND", "", g)
b.c("C18", "2.2uF 50V X7R", "VBUS", "GND", "", g, C8)
b.c("C19", "100nF 16V", "CB", "SW", "", g)
b.add("D2", "Device:D_Schottky", "Diode_SMD:D_SOD-123F", "PMEG6010CEH", {"1": "SW", "2": "GND"}, "", g, "PMEG6010CEH")
b.add("L1", "Device:L", "Inductor_SMD:L_Changjiang_FNR4030S", "22uH", {"1": "SW", "2": "3V3"}, "", g, "FNR4030S220MT")
b.c("C20", "22uF 6.3V X7T", "3V3", "GND", "", g, C8, "GRM21BD70J226ME44L")
b.c("C21", "22uF 6.3V X7T", "3V3", "GND", "", g, C8, "GRM21BD70J226ME44L")
b.r("R3", "33k 1%", "3V3", "FB", "", g)
b.r("R4", "10k 1%", "FB", "GND", "", g)
b.r("R5", "100k", "VBUS", "SHDN", "", g)
b.r("R6", "10k", "3V3", "FAULT", "", g)
b.r("R7", "2.2k", "3V3", "DRV_MISO", "", g)
b.r("R8", "10k", "DRV_EN", "GND", "", g)

# --- Three half bridges ---------------------------------------------------
for k, p in enumerate("ABC"):
    g = "Phase " + p
    n = (k + 1) * 100
    for j, (gate, d, s) in enumerate((("GH" + p, "VBUS", "PH_" + p), ("GL" + p, "PH_" + p, "SP" + p))):
        b.add("Q%d" % (2 * k + j + 1), "own:CSD18543Q3A", "Package_SON:VSON-8_3.3x3.3mm_P0.65mm_NexFET", "CSD18543Q3A", {"4": gate, "5": d, "1": s, "2": s, "3": s}, "", g, "CSD18543Q3A")
    b.r("R%d" % (n + 1), "5mR 1W 1%", "SP" + p, "GND", "", g, C12, "WSLP12065L000FEA")
    b.add("NT%d" % (k + 1), "Device:NetTie_2", "NetTie:NetTie-2_SMD_Pad0.5mm", "Sense line", {"1": "GND", "2": "SN" + p}, "", g)
    b.r("R%d" % (n + 2), "100", "SO" + p, "I" + p, "", g)
    b.c("C%d" % (n + 1), "1nF 50V C0G", "I" + p, "GND", "", g)
    b.add("J%d" % (k + 3), "Connector_Generic:Conn_01x01", WIRE, "Phase " + p, {"1": "PH_" + p}, "", g)

# --- Processor ------------------------------------------------------------
g = "Processor"
MCU = "MCU_ST_STM32G4:STM32G431CBUx"
used = {"PA0": "IA", "PA1": "IB", "PA2": "IC", "PA3": "VBUS_SENSE", "PB1": "T_BOARD", "PB0": "T_MOTOR",
        "PA8": "INHA", "PA9": "INHB", "PA10": "INHC", "PB13": "INLA", "PB14": "INLB", "PB15": "INLC", "PB12": "FAULT", "PB2": "DRV_EN",
        "PA15": "DRV_CS", "PB3": "DRV_SCK", "PB4": "DRV_MISO", "PB5": "DRV_MOSI",
        "PA4": "ENC_CS", "PA5": "ENC_SCK", "PA6": "ENC_MISO", "PA7": "ENC_MOSI", "PB6": "ENC_A", "PB7": "ENC_B", "PB9": "ENC_I",
        "PA11": "CAN_RX", "PA12": "CAN_TX", "PB11": "UART_TX", "PB10": "UART_RX", "PA13": "SWDIO", "PA14": "SWCLK", "PG10": "NRST", "PB8": "BOOT0",
        "PF0": "XIN", "PF1": "XOUT", "PC6": "LED_OK", "PC10": "LED_ERR", "PC13": None, "PC14": None, "PC15": None, "PC4": None, "PC11": None}
b.add("U2", MCU, "Package_DFN_QFN:QFN-48-1EP_7x7mm_P0.5mm_EP5.6x5.6mm_ThermalVias", "STM32G431CBU3", {**used, "VBAT": "3V3", "VDD": "3V3", "VDDA": "3V3A", "VREF+": "3V3A", "VSS": "GND"}, "", g, "STM32G431CBU3")
for i in (22, 23, 24, 25):
    b.c("C%d" % i, "100nF 16V", "3V3", "GND", "", g)
b.c("C26", "4.7uF 6.3V X7R", "3V3", "GND", "", g, "0603_1608Metric")
b.add("FB1", "Device:FerriteBead_Small", "Inductor_SMD:L_0402_1005Metric", "600R at 100MHz", {"1": "3V3", "2": "3V3A"}, "", g, "BLM15AG601SN1D")
b.c("C27", "1uF 16V X7R", "3V3A", "GND", "", g, "0603_1608Metric")
b.c("C28", "100nF 16V", "3V3A", "GND", "", g)
b.c("C29", "100nF 16V", "NRST", "GND", "", g)
b.r("R9", "10k", "BOOT0", "GND", "", g)
b.add("Y1", "Device:Crystal_GND24", "Crystal:Crystal_SMD_3225-4Pin_3.2x2.5mm", "12MHz 12pF", {"1": "XIN", "3": "XOUT", "2": "GND", "4": "GND"}, "", g, "ABM8AIG-12.000MHZ-12-2Z-T3")
b.c("C30", "18pF C0G", "XIN", "GND", "", g)
b.c("C31", "18pF C0G", "XOUT", "GND", "", g)
b.add("D3", "Device:LED", "LED_SMD:LED_0603_1608Metric", "green", {"2": "LED_OK", "1": "LED_OK_K"}, "", g, "generic")
b.r("R10", "680", "LED_OK_K", "GND", "", g)
b.add("D4", "Device:LED", "LED_SMD:LED_0603_1608Metric", "red", {"2": "LED_ERR", "1": "LED_ERR_K"}, "", g, "generic")
b.r("R11", "680", "LED_ERR_K", "GND", "", g)

# --- Encoder --------------------------------------------------------------
g = "Encoder"
ENC = "Sensor_Magnetic:AS5047D"                    # the AS5047P has the same pins
b.retype(ENC, "12", "power_in")                    # 3.3 V operation: joined to VDD, so its own regulator is off
b.add("U3", ENC, "Package_SO:TSSOP-14_4.4x5mm_P0.65mm", "AS5047P", {"1": "ENC_CS", "2": "ENC_SCK", "3": "ENC_MISO", "4": "ENC_MOSI", "5": "GND", "6": "ENC_B", "7": "ENC_A", "8": None, "9": None, "10": None,
                                                                   "11": "3V3", "12": "3V3", "13": "GND", "14": "ENC_I"}, "", g, "AS5047P-ATSM")
b.c("C32", "100nF 16V", "3V3", "GND", "", g)
b.c("C33", "1uF 16V X7R", "3V3", "GND", "", g, "0603_1608Metric")
b.r("R12", "10k", "3V3", "ENC_CS", "", g)

# --- CAN, temperature, programming ----------------------------------------
g = "CAN bus plug"
b.add("U4", "Interface_CAN_LIN:TCAN332", "Package_TO_SOT_SMD:SOT-23-8", "TCAN332", {"TXD": "CAN_TX", "RXD": "CAN_RX", "VCC": "3V3", "GND": "GND", "CANH": "CANH", "CANL": "CANL", "NC": None}, "", g, "TCAN332DCNR")
b.c("C34", "100nF 16V", "3V3", "GND", "", g)
b.add("J6", "Connector_Generic:Conn_01x04", "Connector_JST:JST_GH_SM04B-GHS-TB_1x04-1MP_P1.25mm_Horizontal", "CAN", {"1": None, "2": "CANH", "3": "CANL", "4": "GND"}, "", g, "SM04B-GHS-TB")
b.add("D5", "own:PESD2CAN", "Package_TO_SOT_SMD:SOT-23", "PESD2CAN", {"1": "CANH", "2": "CANL", "3": "GND"}, "", g, "PESD2CAN")
b.r("R13", "120", "CANH", "CAN_T", "", g, C8)
b.add("JP1", "Jumper:SolderJumper_2_Open", "Jumper:SolderJumper-2_P1.3mm_Open_RoundedPad1.0x1.5mm", "Last on bus", {"1": "CAN_T", "2": "CANL"}, "", g)
g = "Temperature"
b.add("TH1", "Device:Thermistor_NTC", "Resistor_SMD:R_0402_1005Metric", "10k NTC, by transistors", {"1": "T_BOARD", "2": "GND"}, "", g, "NCP15XH103F03RC")
b.r("R14", "10k 1%", "3V3A", "T_BOARD", "", g)
b.c("C35", "100nF 16V", "T_BOARD", "GND", "", g)
b.add("J7", "Connector_Generic:Conn_01x02", "Connector_JST:JST_SH_SM02B-SRSS-TB_1x02-1MP_P1.00mm_Horizontal", "Winding NTC", {"1": "T_MOTOR", "2": "GND"}, "", g, "SM02B-SRSS-TB")
b.r("R15", "10k 1%", "3V3A", "T_MOTOR", "", g)
b.c("C36", "100nF 16V", "T_MOTOR", "GND", "", g)
g = "Programming pads and screw holes"
for i, net in enumerate(("3V3", "GND", "SWDIO", "SWCLK", "NRST", "UART_TX", "UART_RX")):
    b.add("TP%d" % (i + 1), "Connector:TestPoint", "TestPoint:TestPoint_Pad_D1.0mm", net, {"1": net}, "", g)
for i in range(1, 5):
    b.add("H%d" % i, "Mechanical:MountingHole", "MountingHole:MountingHole_2.2mm_M2", "M2 screw", {}, "", g)

if __name__ == "__main__":
    b.write(flags=("VBUS", "GND", "3V3", "3V3A"))
    print(len(b.parts), "parts")

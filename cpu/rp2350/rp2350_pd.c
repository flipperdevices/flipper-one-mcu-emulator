/* m33mu -- an ARMv8-M Emulator
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 *
 * USB PD helpers shared by the port controller and the partner models.
 */
#include "rp2350/rp2350_pd.h"

mm_u32 mm_pd_crc32(const mm_u8 *b, size_t n)
{
    mm_u32 crc = 0xffffffffu;
    size_t i;
    int k;
    for (i = 0; i < n; i++) {
        crc ^= b[i];
        for (k = 0; k < 8; k++) crc = (crc & 1u) ? (crc >> 1) ^ 0xedb88320u : crc >> 1;
    }
    return ~crc;
}

mm_u32 mm_pd_frame_us(mm_u32 n)
{
    /* 64 preamble bits, 4 K-codes of 5 bits, then 10 bits a byte, 8 symbols
     * of CRC and EOP; 300 kbit/s is 10/3 us a bit */
    mm_u32 bits = 64u + 20u;
    if (n != 0u) bits += n * 10u + 40u + 5u;
    return (bits * 10u + 2u) / 3u;
}

const char *mm_pd_msg_name(mm_u16 h)
{
    static const char *const ctrl[0x20] = {
        0, "GoodCRC", "GotoMin", "Accept", "Reject", "Ping", "PS_RDY", "Get_Source_Cap", "Get_Sink_Cap",
        "DR_Swap", "PR_Swap", "VCONN_Swap", "Wait", "Soft_Reset", "Data_Reset", "Data_Reset_Complete",
        "Not_Supported", "Get_Source_Cap_Extended", "Get_Status", "FR_Swap", "Get_PPS_Status",
        "Get_Country_Codes", "Get_Sink_Cap_Extended", "Get_Source_Info", "Get_Revision"};
    static const char *const data[0x20] = {
        0, "Source_Capabilities", "Request", "BIST", "Sink_Capabilities", "Battery_Status", "Alert",
        "Get_Country_Info", "Enter_USB", "EPR_Request", "EPR_Mode", "Source_Info", "Revision", 0, 0,
        "Vendor_Defined"};
    static const char *const ext[0x20] = {
        0, "Source_Capabilities_Extended", "Status", "Get_Battery_Cap", "Get_Battery_Status",
        "Battery_Capabilities", "Get_Manufacturer_Info", "Manufacturer_Info", "Security_Request",
        "Security_Response", "Firmware_Update_Request", "Firmware_Update_Response", "PPS_Status",
        "Country_Info", "Country_Codes", "Sink_Capabilities_Extended", "Extended_Control",
        "EPR_Source_Capabilities", "EPR_Sink_Capabilities"};
    const char *s;
    mm_u32 t = MM_PD_HDR_TYPE(h);
    if (MM_PD_HDR_EXT(h)) s = ext[t];
    else if (MM_PD_HDR_NDO(h) != 0u) s = data[t];
    else s = ctrl[t];
    return s != 0 ? s : "Reserved";
}

const char *mm_pd_sop_name(enum mm_pd_sop sop)
{
    static const char *const names[] = {"SOP", "SOP'", "SOP''", "SOP'_Debug", "SOP''_Debug", "Hard_Reset",
                                        "Cable_Reset"};
    return (mm_u32)sop < 7u ? names[sop] : "?";
}

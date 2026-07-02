# CI1302 / Yahboom YB-MAD01 Smart Cane Voice Plan

Official resources:
- Main repo: https://github.com/YahboomTechnology/Voice_Module_ASR-TTS
- Tutorial page: https://www.yahboom.net/study/Voice_Module_ASR-TTS
- Software Tools: https://drive.google.com/drive/folders/1MfKwhKYessVVubZpf_iVD7-MW9ksk-no?usp=drive_link
- Communication Protocol: https://drive.google.com/drive/folders/1Ha4U6p4yqWLXBsV5C_EZ797Rzf9uMSqg?usp=drive_link
- Firmware: https://drive.google.com/drive/folders/1tKh7anJeDDsBjqOi9ATDeRtD6Ubi86wc?usp=drive_link

Confirmed UART broadcast frame:
AA 55 FF <broadcast_id> FB

Generated local files:
- F:\smart cane\Yahboom_Downloads\Communication_Protocol\Command Word Broadcast Word Protocol List V3_SMART_CANE.xlsx
- F:\smart cane\Yahboom_Downloads\Communication_Protocol\Command_Word_Broadcast_SMART_CANE_preview.png

Custom broadcast word workflow:
1. Use the generated SMART_CANE Excel copy with rows added at the bottom as Broadcast words / Passive.
2. Upload the SMART_CANE table to ChipIntelli Voice AI Platform to generate firmware.
3. Download the generated voice firmware.
4. Use PACK_UPDATE_TOOL.exe from Software Tools to burn firmware into the voice chip.
5. Keep STM32 main.c CI1302 IDs matched with this table.

Important:
Do not reuse the factory garbage-classification IDs. The old IDs are why the module said phrases such as watermelon / wet waste.

SET(SOURCES screens/ui_BootScreen.c
    screens/ui_MainSpeedo.c
    screens/ui_OtherData.c
    screens/ui_RPMAFR.c
    screens/ui_Settings.c
    screens/ui_SetOdo.c
    ui.c
    components/ui_comp_hook.c
    ui_helpers.c
    ui_events.c
    images/ui_img_bootscreen_png.c
    images/ui_img_gauge_background_png.c
    images/ui_img_gauge_needle_png.c
    images/ui_img_gaugeoutline_png.c
    images/ui_img_needle_no_shadow65_png.c
    images/ui_img_tach_background_800_png.c
    images/ui_img_tach_scale_800_png.c
    fonts/ui_font_DIN_1451_Mittelschrift_.c
    fonts/ui_font_DIN_1451__96.c
    fonts/ui_font_DSGE7_Classic_140.c
    fonts/ui_font_DSGE7_Classic_48.c
    fonts/ui_font_DSGE7_Classic_80.c)

add_library(ui ${SOURCES})

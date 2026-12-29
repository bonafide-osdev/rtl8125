MODULE_NAME = rtl8125
C_CODE = main.c rtl8125.c
ASM_CODE =
CLEAN =
ALL_TARGETS =

LDOPTS = $(STAGING)/lib/libdevmgr.a
ALL_OBJS = $(STAGING)/lib/libdevmgr.a

include $(BUILD_HELPERS)/Makefile.user

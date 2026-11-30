# btstack-spp needs the BTstack sources, which are not part of this BSP
# (see README.md, "Bluetooth"). Without them this directory is skipped.
BTSTACK_ROOT ?= $(CURDIR)/btstack
export BTSTACK_ROOT

ifeq ($(wildcard $(BTSTACK_ROOT)/src/hci.h),)
all install hinstall clean iclean spotless uninstall huninstall:
	@echo "btstack-spp: skipped, no BTstack sources in $(BTSTACK_ROOT)"
else
LIST=CPU
include recurse.mk
endif

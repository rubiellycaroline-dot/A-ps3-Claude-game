TITLE      := Noite Morta
APPID      := NOITEMORT0
CONTENTID  := UP0001-$(APPID)_00-0000000000000000
PKGFILES   := release

TARGET     := $(notdir $(CURDIR))
BUILD      := build
SOURCES    := source
DATA       := data
INCLUDES   := include

CFLAGS     := -g -O2 -Wall -std=c11 -mcpu=cell $(MACHDEP) $(INCLUDE)
LDFLAGS    := $(MACHDEP) -Wl,-Map,$(notdir $@).map

LIBS       := -ltiny3d -lfont -lrsx -lgcm_sys -lio -lsysutil -lrt -llv2

include $(PSL1GHT)/ppu_rules

pkg: $(OUTPUT).self
	@mkdir -p $(PKGFILES)/USRDIR
	@cp $(DATA)/ICON0.PNG $(PKGFILES)/ 2>/dev/null || true
	@cp $(DATA)/PIC1.PNG $(PKGFILES)/ 2>/dev/null || true
	@$(PSL1GHT)/bin/sfo.py --title "$(TITLE)" --appid "$(APPID)" -f $(PSL1GHT)/bin/sfo.xml $(PKGFILES)/PARAM.SFO
	@$(PSL1GHT)/bin/make_self_npdrm $(OUTPUT).elf $(PKGFILES)/USRDIR/EBOOT.BIN $(CONTENTID)
	@$(PSL1GHT)/bin/pkg.py --contentid $(CONTENTID) $(PKGFILES)/ $(TARGET).pkg
	@echo "PKG gerado com sucesso: $(TARGET).pkg"

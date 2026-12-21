TITLE      := Noite Morta
APPID      := NOITEMORT
CONTENTID  := UP0001-$(APPID)_00-0000000000000000
PKGFILES   := release

TARGET     := Noite-Morta
BUILD      := build
SOURCES    := source
DATA       := data
INCLUDES   := include

include $(PSL1GHT)/ppu_rules

LIBS       := -lfont3d -ltiny3d -lrsx -lsimdmath -lgcm_sys -lio -lsysutil -lrt -llv2 -lm
CFLAGS     = -g -O2 -Wall -std=c11 -mcpu=cell $(MACHDEP) $(INCLUDE)
LDFLAGS    = $(MACHDEP) -Wl,-Map,$(notdir $@).map

ifneq ($(BUILD),$(notdir $(CURDIR)))

export OUTPUT   := $(CURDIR)/$(TARGET)
export VPATH    := $(foreach dir,$(SOURCES),$(CURDIR)/$(dir)) \
                   $(foreach dir,$(DATA),$(CURDIR)/$(dir))
export DEPSDIR  := $(CURDIR)/$(BUILD)
export BUILDDIR := $(CURDIR)/$(BUILD)

CFILES   := $(foreach dir,$(SOURCES),$(notdir $(wildcard $(dir)/*.c)))
CPPFILES := $(foreach dir,$(SOURCES),$(notdir $(wildcard $(dir)/*.cpp)))
SFILES   := $(foreach dir,$(SOURCES),$(notdir $(wildcard $(dir)/*.S)))
BINFILES := $(foreach dir,$(DATA),$(notdir $(wildcard $(dir)/*.bin)))

export OFILES := $(BINFILES:.bin=.bin.o) \
                 $(CPPFILES:.cpp=.o) \
                 $(CFILES:.c=.o) \
                 $(SFILES:.S=.o)

export INCLUDE := $(foreach dir,$(INCLUDES),-I$(CURDIR)/$(dir)) \
                  $(LIBPSL1GHT_INC) \
                  -I$(CURDIR)/$(BUILD) \
                  -I$(PORTLIBS)/include
export LIBPATHS := $(LIBPSL1GHT_LIB) -L$(PORTLIBS)/lib

.PHONY: $(BUILD) clean pkg

$(BUILD):
	@[ -d $@ ] || mkdir -p $@
	@$(MAKE) --no-print-directory -C $(BUILD) -f $(CURDIR)/Makefile

clean:
	@rm -rf $(BUILD) $(OUTPUT).elf $(OUTPUT).self $(OUTPUT).fake.self $(OUTPUT).pkg

pkg: $(BUILD)
	@mkdir -p $(PKGFILES)/USRDIR
	@cp $(DATA)/ICON0.PNG $(PKGFILES)/ 2>/dev/null || true
	@cp $(DATA)/PIC1.PNG $(PKGFILES)/ 2>/dev/null || true
	@$(PSL1GHT)/bin/sfo.py --title "$(TITLE)" --appid "$(APPID)" -f $(PSL1GHT)/bin/sfo.xml $(PKGFILES)/PARAM.SFO
	@$(PSL1GHT)/bin/make_self_npdrm $(OUTPUT).elf $(PKGFILES)/USRDIR/EBOOT.BIN $(CONTENTID)
	@$(PSL1GHT)/bin/pkg.py --contentid $(CONTENTID) $(PKGFILES)/ $(TARGET).pkg
	@echo "PKG gerado com sucesso: $(TARGET).pkg"

else

DEPENDS := $(OFILES:.o=.d)

$(OUTPUT).elf: $(OFILES)

-include $(DEPENDS)

endif

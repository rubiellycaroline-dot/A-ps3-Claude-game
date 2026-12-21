.SUFFIXES:

ifeq ($(strip $(PSL1GHT)),)
$(error "Por favor, configure PSL1GHT no seu ambiente.")
endif

include $(PSL1GHT)/ppu_rules

export LD := $(PREFIX)gcc
TARGET      := noite_morta
BUILD       := build
SOURCES     := source
INCLUDES    := include

TITLE       := Noite Morta
APPID       := NMORTA001
CONTENTID   := UP0001-$(APPID)_00-0000000000000000
PKGFILES    := release

CFLAGS      := -O2 -Wall -std=c11 $(MACHDEP) $(INCLUDE)
LDFLAGS     := $(MACHDEP) -Wl,-Map,$(notdir $@).map
LIBS        := -ltiny3d -lfont -lsimdmath -lgcm_sys -lio -lsysutil -lrt -llv2 -lm

export OUTPUT   := $(CURDIR)/$(TARGET)
export VPATH    := $(foreach dir,$(SOURCES),$(CURDIR)/$(dir))
export DEPSDIR  := $(CURDIR)/$(BUILD)

CFILES      := $(foreach dir,$(SOURCES),$(notdir $(wildcard $(dir)/*.c)))
export OFILES   := $(CFILES:.c=.o)

export INCLUDE  := $(foreach dir,$(INCLUDES),-I$(CURDIR)/$(dir)) \
                   -I$(PORTLIBS)/include -I$(PSL1GHT)/ppu/include
export LIBPATHS := -L$(PORTLIBS)/lib -L$(PSL1GHT)/ppu/lib

.PHONY: $(BUILD) pkg clean all

all: $(BUILD)

$(BUILD):
	@[ -d $@ ] || mkdir -p $@
	@$(MAKE) --no-print-directory -C $(BUILD) -f $(CURDIR)/Makefile

pkg: all
	@mkdir -p $(PKGFILES)/USRDIR
	@cp $(TARGET).self $(PKGFILES)/USRDIR/EBOOT.BIN
	@sfo.py -t "$(TITLE)" -i $(APPID) $(PKGFILES)/PARAM.SFO
	@pkg.py --contentid $(CONTENTID) $(PKGFILES)/ $(TARGET).pkg

clean:
	@rm -fr $(BUILD) $(TARGET).elf $(TARGET).self $(PKGFILES) $(TARGET).pkg

else

DEPENDS := $(OFILES:.o=.d)
$(OUTPUT).elf: $(OFILES)
-include $(DEPENDS)

endif

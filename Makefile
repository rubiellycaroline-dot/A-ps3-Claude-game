TITLE      := Noite Morta
APPID      := NMORTA001
CONTENTID  := UP0001-$(APPID)_00-0000000000000000
PKGFILES   := release

TARGET     := noite_morta
BUILD      := build
SOURCES    := source
INCLUDES   := include

include $(PSL1GHT)/ppu_rules

export LD := $(PREFIX)gcc
LIBS       := -lfont3d -ltiny3d -lrsx -lsimdmath -lgcm_sys -laudio -lio -lsysutil -lrt -llv2 -lm
CFLAGS     = -g -O2 -Wall -std=gnu11 -mcpu=cell $(MACHDEP) $(INCLUDE)
LDFLAGS    = $(MACHDEP) -Wl,-Map,$(notdir $@).map

ROOT       ?= $(CURDIR)
export ROOT

ifneq ($(CURDIR),$(ROOT)/$(BUILD))

export OUTPUT   := $(CURDIR)/$(TARGET)
export VPATH    := $(foreach dir,$(SOURCES),$(CURDIR)/$(dir))
export DEPSDIR  := $(CURDIR)/$(BUILD)
export BUILDDIR := $(CURDIR)/$(BUILD)

CFILES   := $(foreach dir,$(SOURCES),$(notdir $(wildcard $(dir)/*.c)))
CPPFILES := $(foreach dir,$(SOURCES),$(notdir $(wildcard $(dir)/*.cpp)))
SFILES   := $(foreach dir,$(SOURCES),$(notdir $(wildcard $(dir)/*.S)))

export OFILES := $(CPPFILES:.cpp=.o) \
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
	@$(MAKE) --no-print-directory -C $(BUILD) -f $(CURDIR)/Makefile $(OUTPUT).elf

clean:
	@rm -rf $(BUILD) $(OUTPUT).elf $(OUTPUT).self $(OUTPUT).fake.self $(OUTPUT).pkg

pkg: $(BUILD) $(OUTPUT).pkg

else

DEPENDS := $(OFILES:.o=.d)

$(OUTPUT).elf: $(OFILES)

-include $(DEPENDS)

endif

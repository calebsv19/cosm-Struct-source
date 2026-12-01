# Explicit headless contact companion. The default/installed app stays unchanged.
CONTACT_BINARY := $(BUILD_DIR)/bin/structural_sim_contact
CONTACT_CORE := $(SHARED_ROOT)/core/core_structural/src/core_structural_contact.c
CONTACT_HEADER := $(SHARED_ROOT)/core/core_structural/include/core_structural_contact.h
CONTACT_IDENTITY := --output $(BUILD_DIR)/contact_identity.json --binary $(CONTACT_BINARY) --compiler $(CC) --flags '$(CPPFLAGS) $(CFLAGS) $(LDFLAGS)' --inputs $(CONTACT_CORE) $(CONTACT_HEADER) $(SHARED_ROOT)/core/core_structural/include/core_structural.h src/mounting_contact/cli.c $(JSON_SOURCE) $(SHARED_ROOT)/shape/external/cjson/cJSON.h make/mounting_contact.mk tools/build_identity.py
.PHONY: contact-build test-mounting-contact
contact-build:
	@mkdir -p $(BUILD_DIR)/bin
	python3 -B tools/build_identity.py --mode capture $(CONTACT_IDENTITY)
	python3 -B tools/host_compile.py -- $(CC) $(CPPFLAGS) $(CFLAGS) -Wno-deprecated-declarations $(CONTACT_CORE) src/mounting_contact/cli.c $(JSON_SOURCE) $(LDFLAGS) -o $(CONTACT_BINARY)
	python3 -B tools/build_identity.py --mode finalize $(CONTACT_IDENTITY)
test-mounting-contact: build contact-build
	python3 -B tests/test_mounting_contact.py --binary $(abspath $(BINARY)) --contact-binary $(abspath $(CONTACT_BINARY))

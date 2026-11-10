BUILD_DIR ?= build
CMAKE ?= cmake
CTEST ?= ctest
CPPCHECK ?= cppcheck
CLANG_TIDY ?= clang-tidy

.PHONY: all configure build test lint check audit gate host-gate clean

all: build

configure:
	$(CMAKE) -S . -B $(BUILD_DIR) -DCMAKE_EXPORT_COMPILE_COMMANDS=ON

build: configure
	$(CMAKE) --build $(BUILD_DIR) --parallel

test: build
	$(CTEST) --test-dir $(BUILD_DIR) --output-on-failure

lint: configure
	$(CPPCHECK) --enable=warning,style,performance,portability \
		--check-level=exhaustive \
		--suppress=objectIndex \
		--suppress=duplInheritedMember \
		--suppress=knownConditionTrueFalse \
		--suppress=variableScope \
		--suppress=shadowFunction \
		--error-exitcode=1 \
		-I include/ include/ src/
	find src -name "*.cpp" | xargs -I {} $(CLANG_TIDY) -p $(BUILD_DIR) {} -- -Iinclude -std=c++20

check: lint test

audit:
	@test -f LICENSE || test -f LICENSE.md || { echo "ERROR: LICENSE or LICENSE.md must exist at repository root"; exit 1; }
	@test -f INTENT.md || { echo "ERROR: INTENT.md must exist at repository root"; exit 1; }
	@test -f README.md || { echo "ERROR: README.md must exist at repository root"; exit 1; }
	@test -f CONTRIBUTING.md || { echo "ERROR: CONTRIBUTING.md must exist at repository root"; exit 1; }

gate: check audit

host-gate: gate

clean:
	rm -rf $(BUILD_DIR)

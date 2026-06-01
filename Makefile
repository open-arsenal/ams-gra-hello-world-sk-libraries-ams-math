BUILD_DIR ?= build
CMAKE ?= cmake
CPPCHECK ?= cppcheck
CLANG_TIDY ?= clang-tidy

.PHONY: all configure build lint check clean

all: build

configure:
	$(CMAKE) -S . -B $(BUILD_DIR) -DCMAKE_EXPORT_COMPILE_COMMANDS=ON

build: configure
	$(CMAKE) --build $(BUILD_DIR) --parallel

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

check: lint

clean:
	rm -rf $(BUILD_DIR)

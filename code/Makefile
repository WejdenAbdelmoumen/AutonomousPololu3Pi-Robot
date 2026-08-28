.PHONY: all build clean remake flash

all: build flash

build:
	make clean
	mkdir build
	cd build && cmake .. && make

clean:
	rm -rf build

remake: 
	cd build && make 

flash:
	picotool load -x build/main.elf

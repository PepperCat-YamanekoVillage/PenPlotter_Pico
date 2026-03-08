setup:
	python3 -m venv .venv && \
	source .venv/bin/activate && \
	pip install pyserial Pillow potracer svg-to-gcode

device:
	platformio device list

convert:
	source .venv/bin/activate && python main.py convert image.png -o output.gcode --max-width 80 --max-height 100 --hatch-direction left-up

send:
	source .venv/bin/activate && python main.py send output.gcode -p /dev/cu.usbmodem1101

manual:
	source .venv/bin/activate && python main.py manual -p /dev/cu.usbmodem1101

clean:
	rm -rf .venv

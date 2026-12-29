CC_HOST ?= cc
CC_ARM  ?= arm-linux-gnueabihf-gcc
CFLAGS  ?= -O2 -Wall -Wextra

.PHONY: all host arm docker-arm clean

all: arm

host: everest_relay.host

everest_relay.host: everest_relay.c
	$(CC_HOST) $(CFLAGS) -o $@ $<

arm: everest_relay.armv7

everest_relay.armv7: everest_relay.c
	$(CC_ARM) $(CFLAGS) -static -s -o $@ $<

# Build a static ARMv7 binary without installing a host cross-toolchain
docker-arm:
	docker run --rm -i debian:12 sh -c '\
	  apt-get update -qq >/dev/null && \
	  apt-get install -y -qq gcc-arm-linux-gnueabihf libc6-dev-armhf-cross >/dev/null && \
	  cat > /tmp/everest_relay.c && \
	  arm-linux-gnueabihf-gcc -O2 -Wall -Wextra -static -s -o /tmp/everest_relay /tmp/everest_relay.c && \
	  cat /tmp/everest_relay' < everest_relay.c > everest_relay.armv7
	chmod 755 everest_relay.armv7

clean:
	rm -f everest_relay.host everest_relay.armv7

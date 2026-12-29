ARG BUILD_FROM=ghcr.io/home-assistant/amd64-base:3.20
FROM ${BUILD_FROM}

RUN apk add --no-cache python3 openssh-client sshpass

COPY bridge /app/bridge
COPY run.sh /run.sh
RUN chmod a+x /run.sh

WORKDIR /app/bridge
CMD [ "/run.sh" ]

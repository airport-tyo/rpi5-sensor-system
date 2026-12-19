FROM debian:bookworm-slim AS builder

RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential \
    ca-certificates \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /app
COPY led-container/Makefile ./Makefile
COPY led-container/src ./src
COPY shared ./shared

RUN make

FROM debian:bookworm-slim AS runtime
WORKDIR /app
COPY --from=builder /app/led-container /usr/local/bin/led-container

CMD ["led-container"]

#!/bin/sh
# First-time setup: random secrets, a private certificate authority and the broker's security database.
#   ./setup.sh admin@example.com robots.example.com
set -e
umask 077
cd "$(dirname "$0")"
[ $# -eq 2 ] || { echo "usage: ./setup.sh <admin email> <public host name>"; exit 1; }
[ -e .env ] && { echo ".env already exists; delete it only if you want to start over"; exit 1; }
rnd() { openssl rand -base64 "$1" | tr -d '/+=\n'; }
mkdir -p secrets/certs secrets/broker
A=$(rnd 15)
MQ=$(rnd 24)
printf 'ADMIN_EMAIL=%s\nADMIN_PASSWORD=%s\nPUBLIC_HOST=%s\nDB_PASSWORD=%s\nJWT_SECRET=%s\nMQTT_PASSWORD=%s\n' "$1" "$A" "$2" "$(rnd 24)" "$(rnd 48)" "$MQ" > .env
C=secrets/certs
openssl req -x509 -newkey rsa:3072 -nodes -days 3650 -subj "/CN=XIVIX CA" -addext "basicConstraints=critical,CA:TRUE" -addext "keyUsage=critical,keyCertSign,cRLSign" -keyout $C/ca.key -out $C/ca.crt 2>/dev/null
openssl req -newkey rsa:2048 -nodes -subj "/CN=$2" -keyout $C/server.key -out $C/server.csr 2>/dev/null
printf 'subjectAltName=DNS:%s,DNS:broker,DNS:localhost,IP:127.0.0.1\nextendedKeyUsage=serverAuth\nkeyUsage=digitalSignature,keyEncipherment\n' "$2" > $C/ext
openssl x509 -req -in $C/server.csr -CA $C/ca.crt -CAkey $C/ca.key -CAcreateserial -days 825 -extfile $C/ext -out $C/server.crt 2>/dev/null
rm $C/server.csr $C/ext
if command -v mosquitto_ctrl >/dev/null 2>&1; then mosquitto_ctrl dynsec init secrets/broker/dynamic-security.json xivix-admin "$MQ" >/dev/null; chmod -R a+rwX secrets/broker
else docker run --rm -v "$PWD/secrets/broker:/d" eclipse-mosquitto:2.0.20 sh -c 'mosquitto_ctrl dynsec init /d/dynamic-security.json xivix-admin "$0" && chown -R mosquitto:mosquitto /d' "$MQ" >/dev/null; fi
chmod 700 secrets; chmod 755 secrets/certs; chmod 644 $C/ca.crt $C/server.crt $C/server.key
echo "Ready. Sign in as $1 with the ADMIN_PASSWORD in cloud/.env, then change nothing in secrets/ by hand."
echo "Start with: docker compose up -d --build"

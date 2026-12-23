#!/bin/bash
# Sets up the server, an Ubuntu machine with nginx. It can be run again to apply changes. The public key belongs to
# the CI and permits nothing but installing the application. Usage:
#   tar -c deploy | ssh user@server 'rm -rf /tmp/deploy && tar -x -C /tmp && sudo /tmp/deploy/setup.sh "ssh-ed25519 AAAA..."'
set -euo pipefail
cd "$(dirname "$0")"
key=${1:?the public key of the CI is required}
user=${SUDO_USER:-user}

DEBIAN_FRONTEND=noninteractive apt-get install -y -q nginx libnginx-mod-http-brotli-static curl > /dev/null
install -m 755 gerasim-deploy /usr/local/bin/gerasim-deploy
install -d -o "$user" -g "$user" /srv/gerasim /srv/gerasim/releases /srv/gerasim/assets

install -m 644 nginx.conf /etc/nginx/sites-available/gerasim
ln -sfn ../sites-available/gerasim /etc/nginx/sites-enabled/gerasim
rm -f /etc/nginx/sites-enabled/default
nginx -t
systemctl enable --now nginx
systemctl reload nginx

keys=/home/$user/.ssh/authorized_keys
sed -i '/gerasim-deploy/d' "$keys"
echo "restrict,command=\"/usr/local/bin/gerasim-deploy\" $key" >> "$keys"
echo "done"

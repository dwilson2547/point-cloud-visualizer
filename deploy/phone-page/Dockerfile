# syntax=docker/dockerfile:1
# The phone page on its own, for https://pcv-edge.danwils.com (docs/phone-control.md).
# Build context is public/phone: docker build -f deploy/phone-page/Dockerfile public/phone
FROM nginxinc/nginx-unprivileged:1.27-alpine
COPY <<'CONF' /etc/nginx/conf.d/default.conf
server {
    listen 8080;
    server_name _;
    root /usr/share/nginx/html;
    server_tokens off;
    absolute_redirect off;

    # The page keeps its own offline copy (sw.js); nothing in between may serve an old one.
    add_header Cache-Control no-cache always;
    add_header Content-Security-Policy "default-src 'self'; script-src 'self' 'unsafe-inline'; style-src 'self' 'unsafe-inline'; base-uri 'none'; form-action 'none'; frame-ancestors 'none'" always;
    add_header X-Content-Type-Options nosniff always;
    add_header Referrer-Policy no-referrer always;

    location / {
        index index.html;
        try_files $uri $uri/ =404;
    }
}
CONF
COPY . /usr/share/nginx/html/

location = /team/api {
    auth_basic off;
    limit_except POST OPTIONS { deny all; }
    client_max_body_size 8k;
    proxy_pass http://127.0.0.1:18571;
    proxy_read_timeout 12s;
}

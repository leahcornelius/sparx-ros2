# Pi diagnostic SSH access

Pi 3 (`sparxpi`) is `192.168.0.178`. Pi 4 (`sparxpi4`) is `192.168.0.108`. Both answered on SSH port 22 from the Windows host. Use the `sparx-diagnostics` account and its dedicated Windows key. Studio continues to use its existing observer account and WSL aliases.

## Owner setup on each Pi

Use an existing trusted admin session or the Pi console. First obtain the fingerprint using `ssh-keygen -lf /etc/ssh/ssh_host_ed25519_key.pub`. Check `hostname` matches the recorded role. Transfer the two reviewed files from this directory and the Windows **public** key `~/.ssh/sparx-diagnostics-ed25519.pub` over your trusted connection. Keep the private key on Windows.

Run from the directory containing those files. These commands assume a new account and new paths. If an account, SSH rule or key file already exists, inspect it before continuing.

```bash
sudo useradd --system --user-group --home-dir /var/lib/sparx-diagnostics \
  --no-create-home --shell /bin/sh sparx-diagnostics
sudo install -d -o root -g root -m 0755 /var/lib/sparx-diagnostics \
  /etc/sparx-diagnostics /usr/local/libexec
sudo install -o root -g root -m 0755 sparx_diagnostics.py /usr/local/libexec/sparx-diagnostics
sudoedit /etc/sparx-diagnostics/authorized_keys
sudo chown root:root /etc/sparx-diagnostics/authorized_keys
sudo chmod 0644 /etc/sparx-diagnostics/authorized_keys
id sparx-diagnostics
sudo passwd -S sparx-diagnostics
```

The key file should have one line. Place `restrict,command="/usr/local/libexec/sparx-diagnostics" ` before the complete `ssh-ed25519 …` public key. Confirm the password is locked and the account has only its own group. Leave the account out of sudo, `dialout`, `adm` and `systemd-journal`.

Back up `/etc/ssh/sshd_config` under a new name. Install `sshd-sparx-diagnostics.conf` as a root-owned file at `/etc/sparx-diagnostics/sshd.conf` and add `Include /etc/sparx-diagnostics/sshd.conf` at the end of `/etc/ssh/sshd_config` using `sudoedit`. The included file begins with its own `Match User` block. Keep the admin session open throughout. Validate syntax and compare effective settings for the diagnostic account and your existing admin/Studio logins before reloading SSH. Substitute the real Windows client address and Pi address in the following command.

```bash
sudo /usr/sbin/sshd -t
sudo /usr/sbin/sshd -T -C user=sparx-diagnostics,host=windows,addr=WINDOWS_IP,laddr=PI_IP,lport=22
sudo systemctl reload ssh.service
```

Check the effective key file and forced command match the snippet, forwarding and PTY allocation are disabled, and the server does not accept another authentication method for this account. If global `AllowUsers` or another `Match` block excludes the account, reconcile it before reloading. Verify a new admin connection still works. Restore the saved SSH config and reload if the new configuration fails.

## Acceptance from Windows

Pin both host keys only after comparing the fingerprints obtained independently. Use strict checking, the dedicated identity, `IdentitiesOnly=yes` and batch mode. A pinned connection must return unit status for `status`, USB enumeration for `usb`, and stable symlink names for `serial`. `revision` returns an optional administrator-published commit from `/etc/sparx-diagnostics/revision`. The token is an operator record of the deployed release.

`journal base`, `journal description`, `journal guard` and `journal health` apply on Pi 3. `journal camera`, `journal lidar` and `journal health` apply on Pi 4. Each request is limited to 40 lines from the named unit in the current boot. A missing or unreadable journal remains unavailable. The account gets no additional journal privileges. Keep the owner’s existing admin session as the source for protected logs and the live checkout identity. Use the existing WSL ROS observer for graph, topic and TF checks.

Expect rejection for an empty command, `id`, `status; id`, a different host role's journal, SFTP, a PTY or forwarding. Confirm the Studio observer and running robot units by checking their existing interfaces. To revoke access, remove this key line. Remove the include and reload SSH after a syntax check if retiring the account.

Reference [OpenSSH server configuration](https://man.openbsd.org/sshd_config.5) and [authorized-key options](https://man.openbsd.org/sshd.8).

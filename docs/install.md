# Installing OpenWrt on an A1470

*Version française : [installation.md](installation.md).* Background and design: [ADR 0005](adr/0005-selecteur-flash1-pied-flash0.md) (in French).

This is v0.2: OpenWrt with Ethernet, USB and SATA, and both Wi-Fi radios (step 7). Tested on one A1470 running Apple firmware 7.7.3. Enabling SSH (step 1) has not been tried on other firmware versions.

## Rules that keep the unit recoverable

Read these before anything else.

1. **Never run `flashctl unlock`** on the Apple firmware: it clears the lock bits of every sector, boot loader included.
2. **Only `flash1` is ever written**, plus the last 8 bytes of `flash0` (by `bin/borne-selecteur bascule`, once). Never `flash4` (the boot loader), never `flash3` (the NVRAM: your unit's radio calibration, MAC addresses and serial number), and never `flash2` yourself (Apple keeps its settings there).
3. **Never run `sysupgrade`**, and never write the `*factory.bin` or `*sysupgrade.bin` images that the OpenWrt build also produces: they carry a valid footer, and Apple's `ACPd` would then rewrite `flash0`. Only the `*initramfs*.bin` kernel is used, inside the image built in step 4. Update Linux with `bin/borne-selecteur linux-maj` only.
4. **No Apple firmware update** while Linux sits in `flash1`.
5. **Power cuts.** Until `bascule` (step 5), a cut is harmless: `flash0` is intact and Apple starts. **During `bascule`, and during any later `reecrit` or `linux-maj`, there is no fallback while the flash is being written**: a cut then can leave the unit needing an SPI programmer. Use a UPS if you can, and wait for the verdict line.
6. **The Apple path is for maintenance only**: unplug the WAN cable before holding the reset button, and do not let your devices join Apple's Wi-Fi. Apple's firmware is unmaintained since 2019 (its Wi-Fi driver has known flaws, CVE-2019-9501/9502).
7. **Every new `flash1` image passes the emulator bench** (`outillage/selecteur/banc.sh`) before it is written: the bench leaves a mark, and `bin/borne-selecteur` refuses to write an image without it. The bench models no cache: it could not see the bug that blocked the Apple path on the first selector (the boot loader leaves the L2 cache on, and code rewritten at an address already executed ran in its old version). It now flags any execution of rewritten code, but it remains an emulator: **test both paths on the unit after every change of the selector** (section 6).
8. **Keep your backup** (step 2) somewhere safe, and **never share it**, nor the `flash1` image built in step 4, which embeds a copy of the Apple firmware: both contain Apple's and Broadcom's copyrighted code.

If the unit no longer boots either system, the way back is an SPI programmer on the flash chip (Macronix MX25L25635, WSON-8 package: a SOIC clip does not fit) and your backup.

## What you need

- A recent Linux PC (glibc 2.41 or later, e.g. Debian 13 or Fedora 42: some tools built in the container run on the host) with `podman`, `git`, `python3` with `venv`, Internet access, and about 30 GB free.
- An Ethernet cable from the PC to a **LAN** port of the unit, for the whole procedure.
- The unit in its usual router mode (Apple's default network, the unit at 10.0.1.1; otherwise use its address everywhere instead, in `.tc-host` or `TC_HOST`), and its admin password (the one set in AirPort Utility).
- This repository: `git clone https://github.com/Amdbs2/openwrt-a1470`. **Run every command from its root**, unless the guide says otherwise.

## 1. Enable SSH on the Apple firmware

The Apple firmware has a hidden SSH server, switched on through Apple's ACP protocol. This project uses the ACP client of [TimeCapsuleSMB](https://github.com/jamesyc/TimeCapsuleSMB), at the commit it was tested with:

```sh
git clone https://github.com/jamesyc/TimeCapsuleSMB vendor/TimeCapsuleSMB
git -C vendor/TimeCapsuleSMB checkout ab53a93dac99a3c11a886abbd9799dbc9b6f4e49
TC_PASS='<admin password>' python3 -I scripts/acp_ssh.py enable 10.0.1.1
```

`enable` restarts the unit: wait about two minutes, then:

```sh
echo 10.0.1.1 > .tc-host            # address of the unit, used by bin/tc-ssh
bin/tc-ssh uptime                   # asks for the admin password once, then shares the connection
```

## 2. Back up the whole flash

Five partitions, each read twice and compared on the PC, then checked against a hash computed on the unit (read only). The block stops at the first difference:

```sh
mkdir -p dumps/sauvegarde
( set -e; cd dumps/sauvegarde
  for n in 0 1 2 3 4; do
    for pass in a b; do ../../bin/tc-ssh "dd if=/dev/rflash$n.raw bs=65536" > flash$n.$pass; done
    cmp flash$n.a flash$n.b
    mv flash$n.a flash$n.bin && rm flash$n.b
    ../../bin/tc-ssh "openssl dgst -sha256 /dev/rflash$n.raw"
  done
  sha256sum flash?.bin | tee SHA256SUMS )
```

You need five files `flash0.bin` to `flash4.bin`, and each `openssl` line must match `SHA256SUMS`. Stop here otherwise.

## 3. Build OpenWrt

```sh
git clone https://git.openwrt.org/openwrt/openwrt.git ~/openwrt-a1470
cd ~/openwrt-a1470 && git checkout "$(cat <this repository>/openwrt/BASE)"
git apply <this repository>/openwrt/a1470.patch
cp -r <this repository>/openwrt/feed/brcmsmac-a1470 <this repository>/openwrt/feed/a1470-ubsan package/kernel/
cp -r <this repository>/openwrt/feed/a1470-fwcutter package/utils/
cd <this repository>
podman build -t localhost/routeur-owrt:trixie -f outillage/openwrt/Containerfile outillage/openwrt
export OWRT_SRC=~/openwrt-a1470
bin/owrt ./scripts/feeds update -a && bin/owrt ./scripts/feeds install -a
OWRT_SSH_KEY=~/.ssh/<your key>.pub outillage/openwrt/construit-service.sh
```

`construit-service.sh` builds twice, in this order: first the full configuration (`a1470-service-complet.config`), which builds the Wi-Fi driver, the mac80211 stack, `hostapd` and `a1470-fwcutter` as modules and programs, from which it makes the **Wi-Fi package** (`~/openwrt-a1470/bin/a1470-paquet-wifi.sqfs`, step 7); then the light image (`a1470-service-essai4.config`, historical name), about 5.9 MB, which fits in `flash1` next to the copy of the Apple firmware (6 MB available) but has no room for the Wi-Fi. The image records the fingerprint of its kernel configuration, and the package carries the same one: the Wi-Fi service refuses a package built for another kernel, whose modules would crash the unit. **An image and the package of the same run go together.** The first run takes one to two hours; the logs are in `~/openwrt-a1470/logs/`.

`a1470-ubsan` only serves a test build of the driver instrumented with UBSan; copying it changes nothing otherwise. The feeds are not pinned (`feeds update` takes the current ones). The margin in `flash1` is small (about 85 KB): if `construit.py` reports "blob Linux trop gros" (Linux image too big), remove packages from the light seed. Of the output, only `bin/targets/bcm53xx/generic/*a1470*initramfs*.bin` is used (rule 3): OpenWrt runs from RAM, and settings are kept by `a1470-config sauve` in a small partition of `flash1`.

## 4. Build and test the `flash1` image

```sh
export OWRT_SRC=~/openwrt-a1470                # again, if this is a new terminal
outillage/selecteur/assemble.sh /tmp/selecteur.bin
python3 -I outillage/selecteur/construit.py --tete /tmp/selecteur.bin \
    --initramfs ~/openwrt-a1470/bin/targets/bcm53xx/generic/*a1470*initramfs*.bin \
    --flash0 dumps/sauvegarde/flash0.bin --defaut linux -o dumps/selecteur
outillage/selecteur/banc.sh dumps/selecteur
```

The first run of the bench creates a Python environment (Unicorn 2.1.4, from PyPI). It must end with `tous les essais passent` ("all tests pass") and `banc : marque écrite`. `construit.py` refuses an image too big for `flash1`. The tools read your backup in `dumps/sauvegarde` (or in `BORNE_DUMPS` if you set it). `dumps/selecteur` contains a copy of the Apple firmware: keep it private too.

## 5. Write the unit (under the Apple firmware)

```sh
bin/borne-selecteur etat                      # read only
bin/borne-selecteur repete                    # rehearses the footer write on flash1
bin/borne-selecteur ecrit                     # erases and writes flash1, reads it back
bin/borne-selecteur bascule --pied-de-flash0  # POINT OF NO RETURN: last 8 bytes of flash0 to zero
```

Each command ends with a success line: `Répétition réussie` (rehearsal done), `sélecteur écrit et relu, empreinte conforme` (written and read back), `Bascule faite` (switch done). The steps are recorded in `dumps/selecteur/etat-borne/`: do not delete it, and do not run `repete` again after its success (it would then refuse, `flash1` being no longer original). Before going on, `etat` must print `flash4 … intact`, `flash3 … intacte`, and `firmware Apple d'origine, pied valide` for both `flash0` and `flash1`. `repete` needs both banks identical, which is the case on a unit whose two banks hold the same Apple firmware; if they differ, stop and report it. Each command re-reads the flash and stops at the first mismatch; until `bascule`, a stop leaves `flash0` intact and Apple starting as before. During `bascule` do not cut power (rule 5); it ends by telling which system starts by default.

## 6. First boots

The selector opens an 8-second window at every start: **the LED blinks green quickly**. Press the reset button only once the blinking has started (an earlier press is seen by the boot loader, which waits for its release), and keep it pressed until the blinking stops.

- **Apple first**, to prove the way back: unplug, wait 10 s, plug in, hold reset during the blinking as above. Apple's firmware starts as before.
- **Then Linux**: unplug, plug in, touch nothing. After 30 to 60 s, renew your PC's address (it moves from 10.0.1.x to 192.168.2.x), then `ssh root@192.168.2.1` with your key.

Note that `acp_ssh.py enable` and `disable` always restart the unit: after the switch, hold reset during that restart's blinking to stay under Apple.

Once both paths work, **switch the Apple SSH server off again**: start Apple (WAN unplugged), then `TC_PASS='<admin password>' python3 -I scripts/acp_ssh.py disable 10.0.1.1`. It logs root in with the admin password over old algorithms; switch it on only when you need it (rewriting `flash1` from Apple).

From then on, Linux is the default and the reset button during the green blinking selects Apple. Save settings with `a1470-config sauve`. A power cycle without touching the button always brings Linux back.

### If one path does not start

Each path is the other's safety net; this is what saved the unit when the first selector blocked the Apple path (green blinking, then an orange LED and nothing).

- **Apple does not start**: power-cycle without touching the button; Linux starts. Do not write anything else. Report it, then rewrite `flash1` from Linux with a corrected image (`bin/borne-selecteur linux-maj`, bench passed).
- **Linux does not start**: power-cycle holding reset during the green blinking; Apple starts. Enable its SSH again (`acp_ssh.py enable`, holding reset during the restart it causes), then rewrite `flash1` from Apple (`bin/borne-selecteur reecrit`).
- **Neither starts**: SPI programmer on the flash chip and your backup.

`linux-maj` and `reecrit` rewrite the selector itself: **during the write there is no fallback** (rule 5). Run them only with a bench-passed image, on a stable power supply, and wait for the verdict line.

## 7. Wi-Fi

The Wi-Fi driver, the mac80211 stack, `hostapd` and `a1470-fwcutter` do not fit in `flash1`: they come from the Wi-Fi package of step 3, written on a USB stick left in the unit. At each start the `a1470-wifi` service waits 60 s (SSH answers meanwhile), mounts the stick, checks the package against the fingerprint you pinned, runs `a1470-fwcutter`, then loads the driver and starts both access points. `a1470-fwcutter` extracts the d11 microcode and the chip's tables from the copy of the Apple firmware in `flash1` of **your** unit, into RAM: nothing of Apple's or Broadcom's is in this repository, in the image or in the package.

1. **Write the package on a USB stick** (everything on the stick is erased; check the device name with `lsblk` first):

   ```sh
   sudo dd if=~/openwrt-a1470/bin/a1470-paquet-wifi.sqfs of=/dev/sdX bs=1M conv=fsync
   ```

   Plug the stick into the USB port of the unit.

2. **Prepare the settings** from the examples in `outillage/openwrt/wifi-exemples/` (in French: [LISEZMOI.md](../outillage/openwrt/wifi-exemples/LISEZMOI.md)). Copy them to a private directory and set `ssid`, `wpa_passphrase` and `country_code` in `ap-5g.conf` and `ap-2g4.conf`. **Do change the example passphrase**: it is valid, and public. `parametres` holds the driver's tuned settings on a single line; keep it as is. Both access points join `br-lan`, the LAN bridge: Wi-Fi clients get their address from OpenWrt's DHCP server like wired ones.

3. **Send them to the unit, pin the package and enable the service**, OpenWrt running:

   ```sh
   T=root@192.168.2.1
   ssh $T 'mkdir -p /etc/a1470-wifi'
   for f in parametres ap-5g.conf ap-2g4.conf; do ssh $T "cat > /etc/a1470-wifi/$f" < <your directory>/$f; done
   ssh $T 'cat > /etc/a1470-wifi/paquet.sha256' < ~/openwrt-a1470/bin/a1470-paquet-wifi.sqfs.sha256
   ssh $T ': > /etc/a1470-wifi/reseau-5g; : > /etc/a1470-wifi/reseau-2g4; touch /etc/a1470-wifi/actif; a1470-config sauve && reboot'
   ```

   The two empty `reseau-*` files keep the access points in `br-lan` (without them each one gets its own network, `192.168.50.0/24` and `192.168.51.0/24`). Without `paquet.sha256` no package is loaded: otherwise any stick plugged into the unit could load kernel modules.

4. **Check**, about two minutes after the restart: `ssh $T 'logread | grep a1470-wifi'` must end with `a1470-wifi: en service` ("in service"), and both networks appear (5 GHz on channel 44 in 80 MHz, 2.4 GHz on channel 1).

If it does not start, the log says why:

- `aucun paquet Wi-Fi sur un support externe` ("no Wi-Fi package on an external medium"): stick missing, badly written, or seen more than 40 s after the service started.
- `aucune empreinte épinglée` ("no pinned fingerprint") or `différente de l'épinglée` ("differs from the pinned one"): the pinned fingerprint is missing or is not the one of this stick (redo step 3 with the `.sha256` of the same build).
- `paquet pour un autre noyau` ("package for another kernel"): the image in `flash1` and the stick come from two different builds. Write both from the same run of `construit-service.sh`.
- `le démarrage précédent n'est pas arrivé au bout` ("the previous start did not finish"): the previous start began loading the driver and never finished (crash and restart). The service then loads nothing, so that a driver crash cannot make the unit restart in a loop. The same message follows a stop without crash at the previous start (`hostapd` refusing its configuration, for instance): look at that start's log first. To try again: `touch /etc/a1470-wifi/force && /etc/init.d/a1470-wifi start`, then `rm /etc/a1470-wifi/force`; **never save** (`a1470-config sauve`) while `force` exists, the safeguard would stay off. If it really is a crash, please report it with the log.
- `chargement refusé` ("loading refused"): `insmod` refused a module (often an unknown parameter in `parametres`; details in `dmesg`).
- `pas de radio enregistrée` ("no radio registered"): the driver loaded without bringing up a radio; see `dmesg | grep -i brcmsmac`, and the `a1470-fwcutter` line in the log (microcode extraction refused, `apple-bank` partition not found).
- `… absent : wl5 non monté` (or `wl2`; "… missing: wl5 not set up"): an `ap-*.conf` file is missing from `/etc/a1470-wifi/`.
- `hostapd` messages (`Line …`, `Could not …`): error in `ap-5g.conf` or `ap-2g4.conf` (passphrase under 8 characters, channel).
- To skip the Wi-Fi once, run `touch /tmp/a1470-wifi-non` during the 60-second delay. To disable it, `rm /etc/a1470-wifi/actif && a1470-config sauve`.

**Limits.** The service sets Linux's regulatory domain to `FR` (`iw reg set FR` in `/usr/sbin/a1470-wifi`): outside France, change that line and `country_code`. DFS channels (52 to 140) are not used. Transmit power starts at gain index 40, regulated by the driver's closed power loop and capped by Apple's own country table read from your firmware (`ac_clm=1`); it was checked to stay at or below the Apple firmware's level on one unit only. On Apple firmware 7.9.1 the extracted files are identical to 7.7.3 except that country table, whose reading by the driver has not been tried: if the driver's log at load (`dmesg | grep -i clm`) reports an error, set `ac_clm=0` in `parametres` (the Linux regulatory database still applies).

## Updating Linux

1. **Refresh the OpenWrt tree** with the new version of this repository (`git pull`), then reset the tree to OpenWrt as it was and apply the new patch; `bin/`, `build_dir/` and the other build outputs are kept, so the next build is shorter:

   ```sh
   cd ~/openwrt-a1470
   git reset -q --hard && git clean -fdq target/linux/bcm53xx package/kernel package/utils
   git checkout "$(cat <this repository>/openwrt/BASE)"
   git apply <this repository>/openwrt/a1470.patch
   cp -r <this repository>/openwrt/feed/brcmsmac-a1470 <this repository>/openwrt/feed/a1470-ubsan package/kernel/
   cp -r <this repository>/openwrt/feed/a1470-fwcutter package/utils/
   cd <this repository>
   export OWRT_SRC=~/openwrt-a1470
   bin/owrt ./scripts/feeds update -a && bin/owrt ./scripts/feeds install -a
   OWRT_SSH_KEY=~/.ssh/<your key>.pub outillage/openwrt/construit-service.sh
   ```

2. **Rebuild the `flash1` image** with the **same** `flash0.bin` and pass the bench (step 4).
3. **With the Wi-Fi**: write the new package on a **second** USB stick (step 7.1), and pin it on the unit; the running Wi-Fi is not affected, and the old package will be refused from the next start on:

   ```sh
   ssh root@192.168.2.1 'cat > /etc/a1470-wifi/paquet.sha256 && a1470-config sauve' < ~/openwrt-a1470/bin/a1470-paquet-wifi.sqfs.sha256
   ```

4. **Write Linux**, OpenWrt running:

   ```sh
   bin/borne-selecteur linux-maj
   ```

   It reaches OpenWrt as `root@192.168.2.1` (`OWRT_HOST` for another address) with your SSH key: load it in your agent (`ssh-add ~/.ssh/<your key>`) or declare it in `~/.ssh/config`. It writes only the `selecteur` partition (selector and Linux), keeps your settings and the Apple copy, and reads everything back. During the write there is no fallback (rule 5). The message `Unlocking …` printed by `mtd` under Linux is harmless: this flash chip has no lock bits, the kernel refuses the request.

5. **Swap the sticks and restart**: unplug the old stick (the Wi-Fi stops: its programs run from it), plug the new one in, then `ssh root@192.168.2.1 reboot`. The new Linux only runs after this restart. Check as in step 7.4. If Linux does not start, see "If one path does not start" above.

## Going back to the original state

**Not tried.** Start Apple (hold reset during the blinking), enable its SSH (step 1; hold reset again during the restart), then write your backup of `flash1` (whose footer is valid) back to `flash1`, then check it:

```sh
bin/tc-ssh "/sbin/flashctl /dev/rflash1.raw erase </dev/null && /bin/dd of=/dev/rflash1.raw ibs=4096 obs=65536" < dumps/sauvegarde/flash1.bin
bin/tc-ssh "/bin/dd if=/dev/rflash1.raw bs=65536 2>/dev/null | openssl dgst -sha256"
grep flash1.bin dumps/sauvegarde/SHA256SUMS      # both hashes must be equal before any restart
```

At the next start the boot loader runs `flash1` (Apple), and ACPd should restore `flash0` from it. During the write there is no fallback (rule 5). Until you do this, the unit keeps starting Apple through the selector with the reset button.

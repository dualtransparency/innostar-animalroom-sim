-----BEGIN PGP SIGNED MESSAGE-----
Hash: SHA512

Format: 1.0
Source: linux-hwe-6.8
Binary: linux-hwe-6.8-headers-6.8.0-149, linux-hwe-6.8-tools-6.8.0-149, linux-hwe-6.8-cloud-tools-6.8.0-149, linux-image-unsigned-6.8.0-149-generic, linux-modules-6.8.0-149-generic, linux-modules-extra-6.8.0-149-generic, linux-headers-6.8.0-149-generic, linux-hwe-6.8-lib-rust-6.8.0-149-generic, linux-image-unsigned-6.8.0-149-generic-dbgsym, linux-tools-6.8.0-149-generic, linux-cloud-tools-6.8.0-149-generic, linux-buildinfo-6.8.0-149-generic, linux-modules-ipu6-6.8.0-149-generic, linux-modules-iwlwifi-6.8.0-149-generic, linux-modules-usbio-6.8.0-149-generic, linux-image-unsigned-6.8.0-149-generic-64k, linux-modules-6.8.0-149-generic-64k, linux-modules-extra-6.8.0-149-generic-64k, linux-headers-6.8.0-149-generic-64k, linux-hwe-6.8-lib-rust-6.8.0-149-generic-64k, linux-image-unsigned-6.8.0-149-generic-64k-dbgsym, linux-tools-6.8.0-149-generic-64k, linux-cloud-tools-6.8.0-149-generic-64k, linux-buildinfo-6.8.0-149-generic-64k, linux-modules-ipu6-6.8.0-149-generic-64k,
 linux-modules-iwlwifi-6.8.0-149-generic-64k, linux-modules-usbio-6.8.0-149-generic-64k, linux-image-unsigned-6.8.0-149-generic-lpae, linux-modules-6.8.0-149-generic-lpae, linux-modules-extra-6.8.0-149-generic-lpae, linux-headers-6.8.0-149-generic-lpae, linux-hwe-6.8-lib-rust-6.8.0-149-generic-lpae, linux-image-unsigned-6.8.0-149-generic-lpae-dbgsym, linux-tools-6.8.0-149-generic-lpae, linux-cloud-tools-6.8.0-149-generic-lpae, linux-buildinfo-6.8.0-149-generic-lpae, linux-modules-ipu6-6.8.0-149-generic-lpae, linux-modules-iwlwifi-6.8.0-149-generic-lpae,
 linux-modules-usbio-6.8.0-149-generic-lpae
Architecture: all amd64 armhf arm64 ppc64el s390x
Version: 6.8.0-149.149~22.04.1
Maintainer: Ubuntu Kernel Team <kernel-team@lists.ubuntu.com>
Standards-Version: 3.9.4.0
Vcs-Git: git://git.launchpad.net/~ubuntu-kernel/ubuntu/+source/linux/+git/jammy -b hwe-6.8-next
Build-Depends: gcc-12, gcc-12-aarch64-linux-gnu [arm64] <cross>, gcc-12-arm-linux-gnueabihf [armhf] <cross>, gcc-12-powerpc64le-linux-gnu [ppc64el] <cross>, gcc-12-riscv64-linux-gnu [riscv64] <cross>, gcc-12-s390x-linux-gnu [s390x] <cross>, gcc-12-x86-64-linux-gnu [amd64] <cross>, debhelper-compat (= 10), cpio, kmod <!stage1>, makedumpfile [amd64] <!stage1>, libcap-dev <!stage1>, libelf-dev <!stage1>, libnewt-dev <!stage1>, libnl-3-dev, libnl-genl-3-dev, libiberty-dev <!stage1>, default-jdk-headless <!stage1>, java-common <!stage1>, rsync [!i386] <!stage1>, libdw-dev <!stage1>, libpci-dev <!stage1>, pkg-config <!stage1>, python3 <!stage1>, python3-dev <!stage1>, python3-setuptools <!stage1>, flex <!stage1>, bison <!stage1>, libunwind8-dev [amd64 arm64 armhf ppc64el] <!stage1>, liblzma-dev <!stage1>, openssl <!stage1>, libssl-dev <!stage1>, libaudit-dev <!stage1>, bc <!stage1>, gawk <!stage1>, libudev-dev <!stage1>, autoconf <!stage1>, automake <!stage1>, libtool <!stage1>, uuid-dev <!stage1>, libnuma-dev [amd64 arm64 ppc64el s390x] <!stage1>, libtraceevent-dev [amd64 arm64 armhf ppc64el s390x riscv64] <!stage1>, libtracefs-dev [amd64 arm64 armhf ppc64el s390x riscv64] <!stage1>, dkms <!stage1>, curl <!stage1>, zstd <!stage1>, pahole [amd64 arm64 armhf ppc64el s390x riscv64] | dwarves (>= 1.21) [amd64 arm64 armhf ppc64el s390x riscv64] <!stage1>, libstdc++-12-dev
Build-Depends-Indep: xmlto <!stage1>, bzip2 <!stage1>, sharutils <!stage1>, asciidoc <!stage1>, python3-docutils <!stage1>
Package-List:
 linux-buildinfo-6.8.0-149-generic deb kernel optional arch=amd64,armhf,arm64,ppc64el,s390x profile=!stage1
 linux-buildinfo-6.8.0-149-generic-64k deb kernel optional arch=arm64 profile=!stage1
 linux-buildinfo-6.8.0-149-generic-lpae deb kernel optional arch=armhf profile=!stage1
 linux-cloud-tools-6.8.0-149-generic deb devel optional arch=amd64,armhf,arm64,ppc64el,s390x profile=!stage1
 linux-cloud-tools-6.8.0-149-generic-64k deb devel optional arch=arm64 profile=!stage1
 linux-cloud-tools-6.8.0-149-generic-lpae deb devel optional arch=armhf profile=!stage1
 linux-headers-6.8.0-149-generic deb devel optional arch=amd64,armhf,arm64,ppc64el,s390x profile=!stage1
 linux-headers-6.8.0-149-generic-64k deb devel optional arch=arm64 profile=!stage1
 linux-headers-6.8.0-149-generic-lpae deb devel optional arch=armhf profile=!stage1
 linux-hwe-6.8-cloud-tools-6.8.0-149 deb devel optional arch=amd64,armhf profile=!stage1
 linux-hwe-6.8-headers-6.8.0-149 deb devel optional arch=all profile=!stage1
 linux-hwe-6.8-lib-rust-6.8.0-149-generic deb devel optional arch=amd64 profile=!stage1
 linux-hwe-6.8-lib-rust-6.8.0-149-generic-64k deb devel optional arch=amd64 profile=!stage1
 linux-hwe-6.8-lib-rust-6.8.0-149-generic-lpae deb devel optional arch=amd64 profile=!stage1
 linux-hwe-6.8-tools-6.8.0-149 deb devel optional arch=amd64,armhf,arm64,ppc64el,s390x profile=!stage1
 linux-image-unsigned-6.8.0-149-generic deb kernel optional arch=amd64,armhf,arm64,ppc64el,s390x profile=!stage1
 linux-image-unsigned-6.8.0-149-generic-64k deb kernel optional arch=arm64 profile=!stage1
 linux-image-unsigned-6.8.0-149-generic-64k-dbgsym deb devel optional arch=arm64 profile=!stage1
 linux-image-unsigned-6.8.0-149-generic-dbgsym deb devel optional arch=amd64,armhf,arm64,ppc64el,s390x profile=!stage1
 linux-image-unsigned-6.8.0-149-generic-lpae deb kernel optional arch=armhf profile=!stage1
 linux-image-unsigned-6.8.0-149-generic-lpae-dbgsym deb devel optional arch=armhf profile=!stage1
 linux-modules-6.8.0-149-generic deb kernel optional arch=amd64,armhf,arm64,ppc64el,s390x profile=!stage1
 linux-modules-6.8.0-149-generic-64k deb kernel optional arch=arm64 profile=!stage1
 linux-modules-6.8.0-149-generic-lpae deb kernel optional arch=armhf profile=!stage1
 linux-modules-extra-6.8.0-149-generic deb kernel optional arch=amd64,armhf,arm64,ppc64el,s390x profile=!stage1
 linux-modules-extra-6.8.0-149-generic-64k deb kernel optional arch=arm64 profile=!stage1
 linux-modules-extra-6.8.0-149-generic-lpae deb kernel optional arch=armhf profile=!stage1
 linux-modules-ipu6-6.8.0-149-generic deb kernel optional arch=amd64,armhf,arm64,ppc64el,s390x profile=!stage1
 linux-modules-ipu6-6.8.0-149-generic-64k deb kernel optional arch=arm64 profile=!stage1
 linux-modules-ipu6-6.8.0-149-generic-lpae deb kernel optional arch=armhf profile=!stage1
 linux-modules-iwlwifi-6.8.0-149-generic deb kernel optional arch=amd64,armhf,arm64,ppc64el,s390x profile=!stage1
 linux-modules-iwlwifi-6.8.0-149-generic-64k deb kernel optional arch=arm64 profile=!stage1
 linux-modules-iwlwifi-6.8.0-149-generic-lpae deb kernel optional arch=armhf profile=!stage1
 linux-modules-usbio-6.8.0-149-generic deb kernel optional arch=amd64,armhf,arm64,ppc64el,s390x profile=!stage1
 linux-modules-usbio-6.8.0-149-generic-64k deb kernel optional arch=arm64 profile=!stage1
 linux-modules-usbio-6.8.0-149-generic-lpae deb kernel optional arch=armhf profile=!stage1
 linux-tools-6.8.0-149-generic deb devel optional arch=amd64,armhf,arm64,ppc64el,s390x profile=!stage1
 linux-tools-6.8.0-149-generic-64k deb devel optional arch=arm64 profile=!stage1
 linux-tools-6.8.0-149-generic-lpae deb devel optional arch=armhf profile=!stage1
Checksums-Sha1:
 27dce9d91afd9433620628fde58a686f5e53cebb 230060117 linux-hwe-6.8_6.8.0.orig.tar.gz
 d74646848b4890978e186d97f1fe433e643810a8 13467720 linux-hwe-6.8_6.8.0-149.149~22.04.1.diff.gz
Checksums-Sha256:
 26512115972bdf017a4ac826cc7d3e9b0ba397d4f85cd330e4e4ff54c78061c8 230060117 linux-hwe-6.8_6.8.0.orig.tar.gz
 078f599a322ed94777da232a60db92beefc936df00e53797f86b1816312f719f 13467720 linux-hwe-6.8_6.8.0-149.149~22.04.1.diff.gz
Files:
 3ce3b99b065c7c0507b82ad0f330e2fd 230060117 linux-hwe-6.8_6.8.0.orig.tar.gz
 04d415c388ed8d9e98fc4d9af9b91a66 13467720 linux-hwe-6.8_6.8.0-149.149~22.04.1.diff.gz
Ubuntu-Compatible-Signing: ubuntu/4 pro/3 livepatch:2025 kmod:2025

-----BEGIN PGP SIGNATURE-----

iQJQBAEBCgA6FiEEcmIhIiwPaN/yG47HiphjGPHUQ2kFAmriVpccHGlhbi53aGl0
ZmllbGRAY2Fub25pY2FsLmNvbQAKCRCKmGMY8dRDadwyD/9H/gV8mCsfCdERazHg
0zLa1fdiidYbK2AmAPm5+1jMETiM1Vl5B9b2HIkKBqmaOdrBwVhznbtsV6Hf9doh
WJ6lNAIUamjCgy9JKvrzlnmneptMYjYw/a7fp4kT1zIT6ubzu8UsgTjbpVvfgNQv
4tTxIcApqjR7jqTYuhS7onbJ+tn8rwPFNlHQ/6szT47l4ETpzsvpg0gWbPOl4eZm
8jZu2RgbhI6L4747L6Xh61zFXcr/yEAkJ1OOAzqSL8EMX5UrKqq6cFeZ/01bhm9K
gKZbm+AMCZaa4nsVIZe6yfX/B+VLbopc4QZAHk0cSewoUVh6GvQBwcMQXQBXcC0J
eD/JVrf3T4VLj1PytMfZbCVRaYz7sDqZDthRBHwd4DRmY7L4oUmHQsBgXzR29O1J
6T3dhJeq7epNdRfFueyTL4e5qmT1wIzJ3THl+FeAwrEA3/fdwvkXrbaYaJ5UrUs+
lneY0eDezztL0LRgSRKiwvzaEwvCb0gK4SlwsbgFL7wNBWChy0gPPwj5PJMHHmLN
ecRTGnVoaU+yFeGZSwmLQVSGpNC7JbsEC8QMMEvYxCYmukpFkUYl4wd08Uwj9QSm
A3bGUTCzlBmfm/rlrCidu7JHB012ak2i0YvnubIiNmJMoOtIfeW4KPCu3NjDE3eW
Bc/mm7yvdIUI1PIP+0y0YHQjxQ==
=5qSR
-----END PGP SIGNATURE-----

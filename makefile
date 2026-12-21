name: Build PS3 PKG

on:
  push:
  workflow_dispatch:

jobs:
  build:
    runs-on: ubuntu-latest

    steps:
      - name: Checkout do repositorio
        uses: actions/checkout@v4

      - name: Instalar dependencias do sistema
        run: |
          sudo apt-get update
          sudo apt-get install -y build-essential git python3 python3-pip libssl-dev zlib1g-dev libgmp-dev libmpfr-dev libmpc-dev wget tar

      - name: Baixar e configurar PS3DEV + PSL1GHT
        run: |
          mkdir -p /tmp/ps3sdk
          cd /tmp/ps3sdk
          URL=$(curl -s https://github.com | grep "browser_download_url.*ubuntu.*tar" | cut -d '"' -f 4 | head -n 1)
          wget -q "$URL" -O ps3dev.tar.gz || wget -q "$URL" -O ps3dev.tar.xz
          sudo mkdir -p /usr/local/ps3dev
          sudo tar -xf ps3dev.tar.* -C /usr/local/ps3dev --strip-components=1 || sudo tar -xf ps3dev.tar.* -C /usr/local
          echo "PS3DEV=/usr/local/ps3dev" >> $GITHUB_ENV
          echo "PSL1GHT=/usr/local/ps3dev/psl1ght" >> $GITHUB_ENV
          echo "PORTLIBS=/usr/local/ps3dev/portlibs/ppu" >> $GITHUB_ENV
          echo "/usr/local/ps3dev/bin" >> $GITHUB_PATH
          echo "/usr/local/ps3dev/ppu/bin" >> $GITHUB_PATH
          echo "/usr/local/ps3dev/spu/bin" >> $GITHUB_PATH
          echo "/usr/local/ps3dev/psl1ght/bin" >> $GITHUB_PATH

      - name: Compilar e instalar Tiny3D e libfont
        run: |
          git clone --depth 1 https://github.com /tmp/tiny3D
          make -C /tmp/tiny3D/library install
          make -C /tmp/tiny3D/libfont install

      - name: Compilar jogo e gerar PKG
        run: make pkg

      - name: Upload do arquivo PKG
        uses: actions/upload-artifact@v4
        with:
          name: noite_morta_pkg
          path: noite_morta.pkg

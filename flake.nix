{
  description = "VISCA-TCP/IP bridge, CLI, and TUI for Cisco TelePresence Precision 60 cameras over native DORIC";

  inputs = {
    nixpkgs.url = "github:NixOS/nixpkgs/b6018f87da91d19d0ab4cf979885689b469cdd41";
  };

  outputs = { self, nixpkgs }:
    let
      systems = [ "x86_64-linux" "aarch64-linux" "x86_64-darwin" "aarch64-darwin" ];
      forAll = f: nixpkgs.lib.genAttrs systems (system: f system nixpkgs.legacyPackages.${system});
    in
    {
      packages = forAll (_system: pkgs:
        let
          pkg = pkgs.rustPlatform.buildRustPackage {
            pname = "cisco-p60-visca-bridge";
            version = "0.1.0";
            src = ./.;
            cargoLock.lockFile = ./Cargo.lock;
          };
        in
        {
          cisco-p60-visca-bridge = pkg;
          default = pkg;
        });

      devShells = forAll (_system: pkgs: {
        default = pkgs.mkShell {
          packages = with pkgs; [
            cargo
            rustc
            clippy
            rustfmt
            python3
          ];
        };
      });

      apps = forAll (system: _pkgs: {
        default = {
          type = "app";
          program = "${self.packages.${system}.default}/bin/cisco-p60-bridge";
        };
      });
    };
}

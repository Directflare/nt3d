{
  inputs = {
    nixpkgs.url = "github:NixOS/nixpkgs/nixos-26.05";

  };
  outputs =
    { self, nixpkgs }:
    let
      pkgs = import nixpkgs {
        system = "x86_64-linux";
        config.allowUnfree = true;
      };
    in
    {
      devShells.x86_64-linux.default = pkgs.mkShell {
        packages = with pkgs; [
          pkg-config
          zlib
          wayland
          go
          go-task
          tinygo
          govulncheck
        ];

        DEV_SHELL_NAME = "Nt3d Engine Development";

        LD_LIBRARY_PATH = pkgs.lib.makeLibraryPath [
          pkgs.wayland
          pkgs.libx11
          pkgs.libxcursor
          pkgs.libxi
          pkgs.libxkbcommon
        ];

      };
    };
}

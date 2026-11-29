{ ... }:
{
  perSystem =
    { inputs', ... }:
    let
      inherit (inputs') breeze;
      native = breeze.devShells.native.overrideAttrs (old: {
        nativeBuildInputs = [
          # 在这里添加其他包
        ]
        ++ (old.nativeBuildInputs or [ ]);
      });
      arm = breeze.devShells.arm.overrideAttrs (old: {
        nativeBuildInputs = [
          # 在这里添加其他包
        ]
        ++ (old.nativeBuildInputs or [ ]);
      });
    in
    {
      devShells = {
        inherit native arm;
        default = arm;
      };
    };
}

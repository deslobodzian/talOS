-- Root module for talOS Lean 4 formal proofs.
-- Importing every module here ensures `lake build` machine-checks the full
-- Flight (wire codecs + voltage safety) and Breeze (safety state machines)
-- verification suite in one command.
import TalosProofs.ProtocolFrame
import TalosProofs.GatewayHealth
import TalosProofs.RtmsUdpFrame
import TalosProofs.VoltageSafety
import TalosProofs.Safety.TrustGate
import TalosProofs.Safety.FieldOrientedArming
import TalosProofs.Safety.RtmsConservation
import TalosProofs.Safety.AutoInterlock

namespace TalosProofs
def version : Nat := 1
end TalosProofs

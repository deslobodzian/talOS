// Side-effect module that installs the DOM shim before `react-dom/client`
// evaluates `canUseDOM` at module load time.
import {installDomShim} from './dom_shim';

if (typeof window === 'undefined' || typeof document === 'undefined') {
  installDomShim();
}

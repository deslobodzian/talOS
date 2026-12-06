import {realpathSync} from 'node:fs';
import {fileURLToPath} from 'node:url';
import {register} from 'tsx/esm/api';

register({
  tsconfig: realpathSync(
    fileURLToPath(new URL('../web/tsconfig.json', import.meta.url)),
  ),
});
await import('../../tests/css_loader.mjs');
await import(`./${process.argv[2] ?? 'auto_ui.test.tsx'}`);

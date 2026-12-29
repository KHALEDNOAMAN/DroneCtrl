// @vitest-environment jsdom
import { cleanup, render } from '@testing-library/react';
import { afterEach, describe, expect, it } from 'vitest';
import { HilChip, HilLike } from './HilChip';

afterEach(cleanup);

const hil = (over: Partial<HilLike> & { linkUp?: boolean } = {}): HilLike => ({
  active: true,
  error: null,
  lag: 0,
  session: { linkUp: over.linkUp ?? true },
  ...over,
});

describe('HilChip', () => {
  it('says the board is flying while a board is connected', () => {
    expect(render(<HilChip hil={hil()} />).getByText(/BOARD FLYING/)).toBeTruthy();
  });
  it('shows a link error even after the board has dropped', () => {
    const v = render(<HilChip hil={hil({ active: false, error: 'board stopped answering', session: null })} />);
    expect(v.getByText(/board stopped answering/)).toBeTruthy();
  });
  it('warns when the RC link is cut', () => {
    expect(render(<HilChip hil={hil({ linkUp: false })} />).getByText(/RC link cut/)).toBeTruthy();
  });
  it('warns when the link runs behind real time', () => {
    expect(render(<HilChip hil={hil({ lag: 1.4 })} />).getByText(/1\.4 s behind/)).toBeTruthy();
  });
  it('is not there at all without a board or an error', () => {
    const v = render(<HilChip hil={hil({ active: false, session: null })} />);
    expect(v.container.textContent).toBe('');
  });
});

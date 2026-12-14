function c = palette()
%PALETTE Central visual tokens for the native flight deck.
c.primary = [0.20 0.78 0.79];
c.onPrimary = [0.04 0.09 0.12];
c.secondary = [0.39 0.65 0.91];
c.warning = [1.00 0.67 0.28];
c.error = [1.00 0.35 0.30];
c.success = [0.42 0.83 0.61];
c.border = [0.23 0.30 0.38];
c.plotColors = [c.primary;c.warning;c.secondary;c.success];
end

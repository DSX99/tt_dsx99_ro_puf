// Half period (ns) of simulated ring `ring` with challenge c (1 bit per element), shared by
// asic_ring_sim.v and tb_asic_puf.v. 15-element rings are about twice as slow.
function real asic_ring_hp(input integer ring, input [14:0] c, input integer nstg);
  integer j;
  real w;
  begin
    w = 0.0;
    for (j = 0; j < nstg; j = j + 1)
      if (c[j]) w = w + 0.017 * (1 + j);
    asic_ring_hp = 0.28 * nstg + 0.0213 * ring + w;
  end
endfunction

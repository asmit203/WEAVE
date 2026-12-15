# Generate the sizing top: python make_top.py L P FI2 > project.v
import sys
L, P, FI2 = int(sys.argv[1]), int(sys.argv[2]), int(sys.argv[3])
t = open(__file__.replace("make_top.py", "size_top.tmpl.v")).read()
lanes = "".join(f"  `SZ_LANE({i})\n" for i in range(L)) + "".join(f"  assign lrd[{i}] = 8'd0;\n" for i in range(L, 4))
pool1 = ("  size_pool #(.L(L), .WITH_LUT(0), .FI2(0)) u_pool1 (\n"
         "      .clk(clk), .rst_n(rstn), .wr(wr && a[15:8] == 8'h11), .waddr(a[6:0]), .wdata(wd),\n"
         "      .raddr(a[6:0]), .rdata(prd1), .from_lanes(to_pool), .to_lanes(pool_ret1));"
         if P == 2 else "  assign prd1 = 8'd0;\n  assign pool_ret1 = {8*L{1'b0}};")
sys.stdout.write(t.replace("@LANES@", lanes).replace("@POOL1@", pool1).replace("@L@", str(L)).replace("@FI2@", str(FI2)))

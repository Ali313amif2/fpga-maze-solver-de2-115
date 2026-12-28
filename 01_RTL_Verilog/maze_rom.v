// =============================================================================
// Module: maze_rom
// Description: Dual-port ROM storing four 16x16 mazes (1024 x 2-bit).
//   Port A: Read by BFS Solver engine
//   Port B: Read by VGA Renderer
//   Cell Encoding: 2'd0 = Open Path, 2'd1 = Wall, 2'd2 = Start, 2'd3 = Goal
// =============================================================================
module maze_rom (
    input  wire       clk,
    input  wire [1:0] maze_sel,
    input  wire [7:0] addr_a,       // {row[3:0], col[3:0]} for Solver
    output reg  [1:0] data_a,
    input  wire [7:0] addr_b,       // {row[3:0], col[3:0]} for VGA Renderer
    output reg  [1:0] data_b,
    output reg  [7:0] start_addr,   // {start_row, start_col}
    output reg  [7:0] goal_addr     // {goal_row, goal_col}
);

    (* ram_init_file = "mazes.mif" *)
    reg [1:0] rom [0:1023];

    initial begin
        // Maze 0: Start=(1,1), Goal=(14,14), Shortest Path=30 steps
        rom[0] = 2'd1; rom[1] = 2'd1; rom[2] = 2'd1; rom[3] = 2'd1; rom[4] = 2'd1; rom[5] = 2'd1; rom[6] = 2'd1; rom[7] = 2'd1; rom[8] = 2'd1; rom[9] = 2'd1; rom[10] = 2'd1; rom[11] = 2'd1; rom[12] = 2'd1; rom[13] = 2'd1; rom[14] = 2'd1; rom[15] = 2'd1;
        rom[16] = 2'd1; rom[17] = 2'd2; rom[18] = 2'd0; rom[19] = 2'd0; rom[20] = 2'd1; rom[21] = 2'd0; rom[22] = 2'd0; rom[23] = 2'd0; rom[24] = 2'd0; rom[25] = 2'd0; rom[26] = 2'd1; rom[27] = 2'd0; rom[28] = 2'd0; rom[29] = 2'd0; rom[30] = 2'd0; rom[31] = 2'd1;
        rom[32] = 2'd1; rom[33] = 2'd1; rom[34] = 2'd1; rom[35] = 2'd0; rom[36] = 2'd1; rom[37] = 2'd0; rom[38] = 2'd1; rom[39] = 2'd1; rom[40] = 2'd1; rom[41] = 2'd0; rom[42] = 2'd1; rom[43] = 2'd0; rom[44] = 2'd1; rom[45] = 2'd1; rom[46] = 2'd0; rom[47] = 2'd1;
        rom[48] = 2'd1; rom[49] = 2'd0; rom[50] = 2'd0; rom[51] = 2'd0; rom[52] = 2'd1; rom[53] = 2'd0; rom[54] = 2'd1; rom[55] = 2'd0; rom[56] = 2'd0; rom[57] = 2'd0; rom[58] = 2'd1; rom[59] = 2'd0; rom[60] = 2'd1; rom[61] = 2'd0; rom[62] = 2'd0; rom[63] = 2'd1;
        rom[64] = 2'd1; rom[65] = 2'd0; rom[66] = 2'd1; rom[67] = 2'd1; rom[68] = 2'd1; rom[69] = 2'd0; rom[70] = 2'd1; rom[71] = 2'd0; rom[72] = 2'd1; rom[73] = 2'd1; rom[74] = 2'd1; rom[75] = 2'd0; rom[76] = 2'd1; rom[77] = 2'd0; rom[78] = 2'd1; rom[79] = 2'd1;
        rom[80] = 2'd1; rom[81] = 2'd0; rom[82] = 2'd1; rom[83] = 2'd0; rom[84] = 2'd0; rom[85] = 2'd0; rom[86] = 2'd1; rom[87] = 2'd0; rom[88] = 2'd0; rom[89] = 2'd0; rom[90] = 2'd0; rom[91] = 2'd0; rom[92] = 2'd1; rom[93] = 2'd0; rom[94] = 2'd0; rom[95] = 2'd1;
        rom[96] = 2'd1; rom[97] = 2'd0; rom[98] = 2'd1; rom[99] = 2'd0; rom[100] = 2'd1; rom[101] = 2'd1; rom[102] = 2'd1; rom[103] = 2'd1; rom[104] = 2'd1; rom[105] = 2'd1; rom[106] = 2'd1; rom[107] = 2'd0; rom[108] = 2'd0; rom[109] = 2'd0; rom[110] = 2'd1; rom[111] = 2'd1;
        rom[112] = 2'd1; rom[113] = 2'd0; rom[114] = 2'd0; rom[115] = 2'd0; rom[116] = 2'd0; rom[117] = 2'd0; rom[118] = 2'd0; rom[119] = 2'd0; rom[120] = 2'd0; rom[121] = 2'd0; rom[122] = 2'd0; rom[123] = 2'd0; rom[124] = 2'd0; rom[125] = 2'd0; rom[126] = 2'd0; rom[127] = 2'd1;
        rom[128] = 2'd1; rom[129] = 2'd0; rom[130] = 2'd1; rom[131] = 2'd1; rom[132] = 2'd1; rom[133] = 2'd1; rom[134] = 2'd1; rom[135] = 2'd1; rom[136] = 2'd1; rom[137] = 2'd1; rom[138] = 2'd1; rom[139] = 2'd0; rom[140] = 2'd1; rom[141] = 2'd0; rom[142] = 2'd0; rom[143] = 2'd1;
        rom[144] = 2'd1; rom[145] = 2'd0; rom[146] = 2'd0; rom[147] = 2'd0; rom[148] = 2'd0; rom[149] = 2'd0; rom[150] = 2'd1; rom[151] = 2'd0; rom[152] = 2'd0; rom[153] = 2'd0; rom[154] = 2'd0; rom[155] = 2'd0; rom[156] = 2'd1; rom[157] = 2'd0; rom[158] = 2'd0; rom[159] = 2'd1;
        rom[160] = 2'd1; rom[161] = 2'd1; rom[162] = 2'd1; rom[163] = 2'd1; rom[164] = 2'd1; rom[165] = 2'd0; rom[166] = 2'd1; rom[167] = 2'd0; rom[168] = 2'd1; rom[169] = 2'd1; rom[170] = 2'd1; rom[171] = 2'd1; rom[172] = 2'd1; rom[173] = 2'd0; rom[174] = 2'd0; rom[175] = 2'd1;
        rom[176] = 2'd1; rom[177] = 2'd0; rom[178] = 2'd0; rom[179] = 2'd0; rom[180] = 2'd1; rom[181] = 2'd0; rom[182] = 2'd1; rom[183] = 2'd0; rom[184] = 2'd0; rom[185] = 2'd0; rom[186] = 2'd0; rom[187] = 2'd0; rom[188] = 2'd1; rom[189] = 2'd0; rom[190] = 2'd0; rom[191] = 2'd1;
        rom[192] = 2'd1; rom[193] = 2'd0; rom[194] = 2'd1; rom[195] = 2'd0; rom[196] = 2'd1; rom[197] = 2'd0; rom[198] = 2'd1; rom[199] = 2'd1; rom[200] = 2'd1; rom[201] = 2'd1; rom[202] = 2'd1; rom[203] = 2'd0; rom[204] = 2'd1; rom[205] = 2'd0; rom[206] = 2'd0; rom[207] = 2'd1;
        rom[208] = 2'd1; rom[209] = 2'd0; rom[210] = 2'd1; rom[211] = 2'd0; rom[212] = 2'd0; rom[213] = 2'd0; rom[214] = 2'd1; rom[215] = 2'd0; rom[216] = 2'd0; rom[217] = 2'd0; rom[218] = 2'd1; rom[219] = 2'd0; rom[220] = 2'd0; rom[221] = 2'd0; rom[222] = 2'd0; rom[223] = 2'd1;
        rom[224] = 2'd1; rom[225] = 2'd0; rom[226] = 2'd0; rom[227] = 2'd0; rom[228] = 2'd0; rom[229] = 2'd0; rom[230] = 2'd1; rom[231] = 2'd0; rom[232] = 2'd1; rom[233] = 2'd0; rom[234] = 2'd0; rom[235] = 2'd0; rom[236] = 2'd0; rom[237] = 2'd0; rom[238] = 2'd3; rom[239] = 2'd1;
        rom[240] = 2'd1; rom[241] = 2'd1; rom[242] = 2'd1; rom[243] = 2'd1; rom[244] = 2'd1; rom[245] = 2'd1; rom[246] = 2'd1; rom[247] = 2'd1; rom[248] = 2'd1; rom[249] = 2'd1; rom[250] = 2'd1; rom[251] = 2'd1; rom[252] = 2'd1; rom[253] = 2'd1; rom[254] = 2'd1; rom[255] = 2'd1;
        // Maze 1: Start=(1,1), Goal=(14,14), Shortest Path=30 steps
        rom[256] = 2'd1; rom[257] = 2'd1; rom[258] = 2'd1; rom[259] = 2'd1; rom[260] = 2'd1; rom[261] = 2'd1; rom[262] = 2'd1; rom[263] = 2'd1; rom[264] = 2'd1; rom[265] = 2'd1; rom[266] = 2'd1; rom[267] = 2'd1; rom[268] = 2'd1; rom[269] = 2'd1; rom[270] = 2'd1; rom[271] = 2'd1;
        rom[272] = 2'd1; rom[273] = 2'd2; rom[274] = 2'd0; rom[275] = 2'd0; rom[276] = 2'd0; rom[277] = 2'd0; rom[278] = 2'd0; rom[279] = 2'd0; rom[280] = 2'd0; rom[281] = 2'd0; rom[282] = 2'd0; rom[283] = 2'd0; rom[284] = 2'd0; rom[285] = 2'd0; rom[286] = 2'd0; rom[287] = 2'd1;
        rom[288] = 2'd1; rom[289] = 2'd0; rom[290] = 2'd1; rom[291] = 2'd1; rom[292] = 2'd1; rom[293] = 2'd1; rom[294] = 2'd1; rom[295] = 2'd1; rom[296] = 2'd1; rom[297] = 2'd1; rom[298] = 2'd1; rom[299] = 2'd1; rom[300] = 2'd1; rom[301] = 2'd1; rom[302] = 2'd0; rom[303] = 2'd1;
        rom[304] = 2'd1; rom[305] = 2'd0; rom[306] = 2'd1; rom[307] = 2'd0; rom[308] = 2'd0; rom[309] = 2'd0; rom[310] = 2'd0; rom[311] = 2'd0; rom[312] = 2'd0; rom[313] = 2'd0; rom[314] = 2'd0; rom[315] = 2'd0; rom[316] = 2'd0; rom[317] = 2'd1; rom[318] = 2'd0; rom[319] = 2'd1;
        rom[320] = 2'd1; rom[321] = 2'd0; rom[322] = 2'd1; rom[323] = 2'd0; rom[324] = 2'd1; rom[325] = 2'd1; rom[326] = 2'd1; rom[327] = 2'd1; rom[328] = 2'd1; rom[329] = 2'd1; rom[330] = 2'd1; rom[331] = 2'd1; rom[332] = 2'd0; rom[333] = 2'd1; rom[334] = 2'd0; rom[335] = 2'd1;
        rom[336] = 2'd1; rom[337] = 2'd0; rom[338] = 2'd1; rom[339] = 2'd0; rom[340] = 2'd1; rom[341] = 2'd0; rom[342] = 2'd0; rom[343] = 2'd0; rom[344] = 2'd0; rom[345] = 2'd0; rom[346] = 2'd0; rom[347] = 2'd1; rom[348] = 2'd0; rom[349] = 2'd1; rom[350] = 2'd0; rom[351] = 2'd1;
        rom[352] = 2'd1; rom[353] = 2'd0; rom[354] = 2'd0; rom[355] = 2'd0; rom[356] = 2'd1; rom[357] = 2'd0; rom[358] = 2'd1; rom[359] = 2'd1; rom[360] = 2'd1; rom[361] = 2'd1; rom[362] = 2'd0; rom[363] = 2'd1; rom[364] = 2'd0; rom[365] = 2'd1; rom[366] = 2'd0; rom[367] = 2'd1;
        rom[368] = 2'd1; rom[369] = 2'd1; rom[370] = 2'd1; rom[371] = 2'd0; rom[372] = 2'd1; rom[373] = 2'd0; rom[374] = 2'd1; rom[375] = 2'd0; rom[376] = 2'd0; rom[377] = 2'd1; rom[378] = 2'd0; rom[379] = 2'd1; rom[380] = 2'd0; rom[381] = 2'd1; rom[382] = 2'd0; rom[383] = 2'd1;
        rom[384] = 2'd1; rom[385] = 2'd0; rom[386] = 2'd0; rom[387] = 2'd0; rom[388] = 2'd1; rom[389] = 2'd0; rom[390] = 2'd1; rom[391] = 2'd0; rom[392] = 2'd0; rom[393] = 2'd1; rom[394] = 2'd0; rom[395] = 2'd1; rom[396] = 2'd0; rom[397] = 2'd0; rom[398] = 2'd0; rom[399] = 2'd1;
        rom[400] = 2'd1; rom[401] = 2'd0; rom[402] = 2'd1; rom[403] = 2'd1; rom[404] = 2'd1; rom[405] = 2'd0; rom[406] = 2'd1; rom[407] = 2'd0; rom[408] = 2'd1; rom[409] = 2'd1; rom[410] = 2'd0; rom[411] = 2'd1; rom[412] = 2'd1; rom[413] = 2'd1; rom[414] = 2'd0; rom[415] = 2'd1;
        rom[416] = 2'd1; rom[417] = 2'd0; rom[418] = 2'd1; rom[419] = 2'd0; rom[420] = 2'd0; rom[421] = 2'd0; rom[422] = 2'd1; rom[423] = 2'd0; rom[424] = 2'd0; rom[425] = 2'd0; rom[426] = 2'd0; rom[427] = 2'd1; rom[428] = 2'd0; rom[429] = 2'd0; rom[430] = 2'd0; rom[431] = 2'd1;
        rom[432] = 2'd1; rom[433] = 2'd0; rom[434] = 2'd1; rom[435] = 2'd0; rom[436] = 2'd1; rom[437] = 2'd1; rom[438] = 2'd1; rom[439] = 2'd1; rom[440] = 2'd1; rom[441] = 2'd1; rom[442] = 2'd0; rom[443] = 2'd1; rom[444] = 2'd0; rom[445] = 2'd1; rom[446] = 2'd1; rom[447] = 2'd1;
        rom[448] = 2'd1; rom[449] = 2'd0; rom[450] = 2'd1; rom[451] = 2'd0; rom[452] = 2'd0; rom[453] = 2'd0; rom[454] = 2'd0; rom[455] = 2'd0; rom[456] = 2'd0; rom[457] = 2'd1; rom[458] = 2'd0; rom[459] = 2'd1; rom[460] = 2'd0; rom[461] = 2'd0; rom[462] = 2'd0; rom[463] = 2'd1;
        rom[464] = 2'd1; rom[465] = 2'd0; rom[466] = 2'd1; rom[467] = 2'd1; rom[468] = 2'd1; rom[469] = 2'd1; rom[470] = 2'd1; rom[471] = 2'd1; rom[472] = 2'd0; rom[473] = 2'd1; rom[474] = 2'd0; rom[475] = 2'd1; rom[476] = 2'd1; rom[477] = 2'd1; rom[478] = 2'd0; rom[479] = 2'd1;
        rom[480] = 2'd1; rom[481] = 2'd0; rom[482] = 2'd0; rom[483] = 2'd0; rom[484] = 2'd0; rom[485] = 2'd0; rom[486] = 2'd0; rom[487] = 2'd0; rom[488] = 2'd0; rom[489] = 2'd1; rom[490] = 2'd0; rom[491] = 2'd0; rom[492] = 2'd0; rom[493] = 2'd0; rom[494] = 2'd3; rom[495] = 2'd1;
        rom[496] = 2'd1; rom[497] = 2'd1; rom[498] = 2'd1; rom[499] = 2'd1; rom[500] = 2'd1; rom[501] = 2'd1; rom[502] = 2'd1; rom[503] = 2'd1; rom[504] = 2'd1; rom[505] = 2'd1; rom[506] = 2'd1; rom[507] = 2'd1; rom[508] = 2'd1; rom[509] = 2'd1; rom[510] = 2'd1; rom[511] = 2'd1;
        // Maze 2: Start=(1,1), Goal=(9,5), Shortest Path=96 steps
        rom[512] = 2'd1; rom[513] = 2'd1; rom[514] = 2'd1; rom[515] = 2'd1; rom[516] = 2'd1; rom[517] = 2'd1; rom[518] = 2'd1; rom[519] = 2'd1; rom[520] = 2'd1; rom[521] = 2'd1; rom[522] = 2'd1; rom[523] = 2'd1; rom[524] = 2'd1; rom[525] = 2'd1; rom[526] = 2'd1; rom[527] = 2'd1;
        rom[528] = 2'd1; rom[529] = 2'd2; rom[530] = 2'd0; rom[531] = 2'd0; rom[532] = 2'd0; rom[533] = 2'd0; rom[534] = 2'd0; rom[535] = 2'd0; rom[536] = 2'd0; rom[537] = 2'd0; rom[538] = 2'd0; rom[539] = 2'd0; rom[540] = 2'd0; rom[541] = 2'd0; rom[542] = 2'd0; rom[543] = 2'd1;
        rom[544] = 2'd1; rom[545] = 2'd1; rom[546] = 2'd1; rom[547] = 2'd1; rom[548] = 2'd1; rom[549] = 2'd1; rom[550] = 2'd1; rom[551] = 2'd1; rom[552] = 2'd1; rom[553] = 2'd1; rom[554] = 2'd1; rom[555] = 2'd1; rom[556] = 2'd1; rom[557] = 2'd1; rom[558] = 2'd0; rom[559] = 2'd1;
        rom[560] = 2'd1; rom[561] = 2'd0; rom[562] = 2'd0; rom[563] = 2'd0; rom[564] = 2'd0; rom[565] = 2'd0; rom[566] = 2'd0; rom[567] = 2'd0; rom[568] = 2'd0; rom[569] = 2'd0; rom[570] = 2'd0; rom[571] = 2'd0; rom[572] = 2'd0; rom[573] = 2'd0; rom[574] = 2'd0; rom[575] = 2'd1;
        rom[576] = 2'd1; rom[577] = 2'd0; rom[578] = 2'd1; rom[579] = 2'd1; rom[580] = 2'd1; rom[581] = 2'd1; rom[582] = 2'd1; rom[583] = 2'd1; rom[584] = 2'd1; rom[585] = 2'd1; rom[586] = 2'd1; rom[587] = 2'd1; rom[588] = 2'd1; rom[589] = 2'd1; rom[590] = 2'd1; rom[591] = 2'd1;
        rom[592] = 2'd1; rom[593] = 2'd0; rom[594] = 2'd0; rom[595] = 2'd0; rom[596] = 2'd0; rom[597] = 2'd0; rom[598] = 2'd0; rom[599] = 2'd0; rom[600] = 2'd0; rom[601] = 2'd0; rom[602] = 2'd0; rom[603] = 2'd0; rom[604] = 2'd0; rom[605] = 2'd0; rom[606] = 2'd0; rom[607] = 2'd1;
        rom[608] = 2'd1; rom[609] = 2'd1; rom[610] = 2'd1; rom[611] = 2'd1; rom[612] = 2'd1; rom[613] = 2'd1; rom[614] = 2'd1; rom[615] = 2'd1; rom[616] = 2'd1; rom[617] = 2'd1; rom[618] = 2'd1; rom[619] = 2'd1; rom[620] = 2'd1; rom[621] = 2'd1; rom[622] = 2'd0; rom[623] = 2'd1;
        rom[624] = 2'd1; rom[625] = 2'd0; rom[626] = 2'd0; rom[627] = 2'd0; rom[628] = 2'd0; rom[629] = 2'd0; rom[630] = 2'd0; rom[631] = 2'd0; rom[632] = 2'd0; rom[633] = 2'd0; rom[634] = 2'd0; rom[635] = 2'd0; rom[636] = 2'd0; rom[637] = 2'd1; rom[638] = 2'd0; rom[639] = 2'd1;
        rom[640] = 2'd1; rom[641] = 2'd0; rom[642] = 2'd1; rom[643] = 2'd1; rom[644] = 2'd1; rom[645] = 2'd1; rom[646] = 2'd1; rom[647] = 2'd1; rom[648] = 2'd1; rom[649] = 2'd1; rom[650] = 2'd1; rom[651] = 2'd1; rom[652] = 2'd0; rom[653] = 2'd1; rom[654] = 2'd0; rom[655] = 2'd1;
        rom[656] = 2'd1; rom[657] = 2'd0; rom[658] = 2'd1; rom[659] = 2'd0; rom[660] = 2'd0; rom[661] = 2'd3; rom[662] = 2'd0; rom[663] = 2'd0; rom[664] = 2'd0; rom[665] = 2'd0; rom[666] = 2'd0; rom[667] = 2'd1; rom[668] = 2'd0; rom[669] = 2'd1; rom[670] = 2'd0; rom[671] = 2'd1;
        rom[672] = 2'd1; rom[673] = 2'd0; rom[674] = 2'd1; rom[675] = 2'd0; rom[676] = 2'd1; rom[677] = 2'd1; rom[678] = 2'd1; rom[679] = 2'd1; rom[680] = 2'd1; rom[681] = 2'd1; rom[682] = 2'd0; rom[683] = 2'd1; rom[684] = 2'd0; rom[685] = 2'd1; rom[686] = 2'd0; rom[687] = 2'd1;
        rom[688] = 2'd1; rom[689] = 2'd0; rom[690] = 2'd1; rom[691] = 2'd0; rom[692] = 2'd0; rom[693] = 2'd0; rom[694] = 2'd0; rom[695] = 2'd0; rom[696] = 2'd0; rom[697] = 2'd0; rom[698] = 2'd0; rom[699] = 2'd0; rom[700] = 2'd0; rom[701] = 2'd1; rom[702] = 2'd0; rom[703] = 2'd1;
        rom[704] = 2'd1; rom[705] = 2'd0; rom[706] = 2'd1; rom[707] = 2'd1; rom[708] = 2'd1; rom[709] = 2'd1; rom[710] = 2'd1; rom[711] = 2'd1; rom[712] = 2'd1; rom[713] = 2'd1; rom[714] = 2'd1; rom[715] = 2'd1; rom[716] = 2'd1; rom[717] = 2'd1; rom[718] = 2'd0; rom[719] = 2'd1;
        rom[720] = 2'd1; rom[721] = 2'd0; rom[722] = 2'd0; rom[723] = 2'd0; rom[724] = 2'd0; rom[725] = 2'd0; rom[726] = 2'd0; rom[727] = 2'd0; rom[728] = 2'd0; rom[729] = 2'd0; rom[730] = 2'd0; rom[731] = 2'd0; rom[732] = 2'd0; rom[733] = 2'd1; rom[734] = 2'd0; rom[735] = 2'd1;
        rom[736] = 2'd1; rom[737] = 2'd1; rom[738] = 2'd1; rom[739] = 2'd1; rom[740] = 2'd1; rom[741] = 2'd1; rom[742] = 2'd1; rom[743] = 2'd1; rom[744] = 2'd1; rom[745] = 2'd1; rom[746] = 2'd1; rom[747] = 2'd1; rom[748] = 2'd0; rom[749] = 2'd0; rom[750] = 2'd0; rom[751] = 2'd1;
        rom[752] = 2'd1; rom[753] = 2'd1; rom[754] = 2'd1; rom[755] = 2'd1; rom[756] = 2'd1; rom[757] = 2'd1; rom[758] = 2'd1; rom[759] = 2'd1; rom[760] = 2'd1; rom[761] = 2'd1; rom[762] = 2'd1; rom[763] = 2'd1; rom[764] = 2'd1; rom[765] = 2'd1; rom[766] = 2'd1; rom[767] = 2'd1;
        // Maze 3: Start=(1,1), Goal=(14,14), Shortest Path=36 steps
        rom[768] = 2'd1; rom[769] = 2'd1; rom[770] = 2'd1; rom[771] = 2'd1; rom[772] = 2'd1; rom[773] = 2'd1; rom[774] = 2'd1; rom[775] = 2'd1; rom[776] = 2'd1; rom[777] = 2'd1; rom[778] = 2'd1; rom[779] = 2'd1; rom[780] = 2'd1; rom[781] = 2'd1; rom[782] = 2'd1; rom[783] = 2'd1;
        rom[784] = 2'd1; rom[785] = 2'd2; rom[786] = 2'd0; rom[787] = 2'd0; rom[788] = 2'd1; rom[789] = 2'd0; rom[790] = 2'd0; rom[791] = 2'd0; rom[792] = 2'd0; rom[793] = 2'd1; rom[794] = 2'd0; rom[795] = 2'd0; rom[796] = 2'd0; rom[797] = 2'd0; rom[798] = 2'd0; rom[799] = 2'd1;
        rom[800] = 2'd1; rom[801] = 2'd1; rom[802] = 2'd0; rom[803] = 2'd0; rom[804] = 2'd1; rom[805] = 2'd0; rom[806] = 2'd1; rom[807] = 2'd1; rom[808] = 2'd0; rom[809] = 2'd1; rom[810] = 2'd0; rom[811] = 2'd1; rom[812] = 2'd1; rom[813] = 2'd1; rom[814] = 2'd0; rom[815] = 2'd1;
        rom[816] = 2'd1; rom[817] = 2'd0; rom[818] = 2'd0; rom[819] = 2'd0; rom[820] = 2'd1; rom[821] = 2'd0; rom[822] = 2'd1; rom[823] = 2'd0; rom[824] = 2'd0; rom[825] = 2'd1; rom[826] = 2'd0; rom[827] = 2'd0; rom[828] = 2'd0; rom[829] = 2'd1; rom[830] = 2'd0; rom[831] = 2'd1;
        rom[832] = 2'd1; rom[833] = 2'd0; rom[834] = 2'd1; rom[835] = 2'd1; rom[836] = 2'd1; rom[837] = 2'd0; rom[838] = 2'd1; rom[839] = 2'd0; rom[840] = 2'd1; rom[841] = 2'd1; rom[842] = 2'd1; rom[843] = 2'd1; rom[844] = 2'd0; rom[845] = 2'd1; rom[846] = 2'd0; rom[847] = 2'd1;
        rom[848] = 2'd1; rom[849] = 2'd0; rom[850] = 2'd1; rom[851] = 2'd0; rom[852] = 2'd0; rom[853] = 2'd0; rom[854] = 2'd1; rom[855] = 2'd0; rom[856] = 2'd0; rom[857] = 2'd0; rom[858] = 2'd0; rom[859] = 2'd1; rom[860] = 2'd0; rom[861] = 2'd0; rom[862] = 2'd0; rom[863] = 2'd1;
        rom[864] = 2'd1; rom[865] = 2'd0; rom[866] = 2'd1; rom[867] = 2'd0; rom[868] = 2'd1; rom[869] = 2'd1; rom[870] = 2'd1; rom[871] = 2'd1; rom[872] = 2'd0; rom[873] = 2'd1; rom[874] = 2'd0; rom[875] = 2'd1; rom[876] = 2'd1; rom[877] = 2'd1; rom[878] = 2'd0; rom[879] = 2'd1;
        rom[880] = 2'd1; rom[881] = 2'd0; rom[882] = 2'd0; rom[883] = 2'd0; rom[884] = 2'd1; rom[885] = 2'd0; rom[886] = 2'd0; rom[887] = 2'd1; rom[888] = 2'd0; rom[889] = 2'd1; rom[890] = 2'd0; rom[891] = 2'd0; rom[892] = 2'd0; rom[893] = 2'd1; rom[894] = 2'd0; rom[895] = 2'd1;
        rom[896] = 2'd1; rom[897] = 2'd1; rom[898] = 2'd1; rom[899] = 2'd0; rom[900] = 2'd1; rom[901] = 2'd0; rom[902] = 2'd0; rom[903] = 2'd1; rom[904] = 2'd0; rom[905] = 2'd1; rom[906] = 2'd1; rom[907] = 2'd1; rom[908] = 2'd0; rom[909] = 2'd1; rom[910] = 2'd0; rom[911] = 2'd1;
        rom[912] = 2'd1; rom[913] = 2'd0; rom[914] = 2'd0; rom[915] = 2'd0; rom[916] = 2'd1; rom[917] = 2'd0; rom[918] = 2'd0; rom[919] = 2'd1; rom[920] = 2'd0; rom[921] = 2'd0; rom[922] = 2'd0; rom[923] = 2'd1; rom[924] = 2'd0; rom[925] = 2'd0; rom[926] = 2'd0; rom[927] = 2'd1;
        rom[928] = 2'd1; rom[929] = 2'd0; rom[930] = 2'd1; rom[931] = 2'd1; rom[932] = 2'd1; rom[933] = 2'd0; rom[934] = 2'd1; rom[935] = 2'd1; rom[936] = 2'd1; rom[937] = 2'd1; rom[938] = 2'd0; rom[939] = 2'd1; rom[940] = 2'd1; rom[941] = 2'd1; rom[942] = 2'd0; rom[943] = 2'd1;
        rom[944] = 2'd1; rom[945] = 2'd0; rom[946] = 2'd1; rom[947] = 2'd0; rom[948] = 2'd0; rom[949] = 2'd0; rom[950] = 2'd0; rom[951] = 2'd0; rom[952] = 2'd0; rom[953] = 2'd1; rom[954] = 2'd0; rom[955] = 2'd0; rom[956] = 2'd0; rom[957] = 2'd1; rom[958] = 2'd0; rom[959] = 2'd1;
        rom[960] = 2'd1; rom[961] = 2'd0; rom[962] = 2'd1; rom[963] = 2'd0; rom[964] = 2'd1; rom[965] = 2'd1; rom[966] = 2'd1; rom[967] = 2'd1; rom[968] = 2'd0; rom[969] = 2'd1; rom[970] = 2'd1; rom[971] = 2'd1; rom[972] = 2'd0; rom[973] = 2'd1; rom[974] = 2'd0; rom[975] = 2'd1;
        rom[976] = 2'd1; rom[977] = 2'd0; rom[978] = 2'd0; rom[979] = 2'd0; rom[980] = 2'd1; rom[981] = 2'd0; rom[982] = 2'd0; rom[983] = 2'd1; rom[984] = 2'd0; rom[985] = 2'd0; rom[986] = 2'd0; rom[987] = 2'd0; rom[988] = 2'd0; rom[989] = 2'd1; rom[990] = 2'd0; rom[991] = 2'd1;
        rom[992] = 2'd1; rom[993] = 2'd0; rom[994] = 2'd1; rom[995] = 2'd1; rom[996] = 2'd0; rom[997] = 2'd0; rom[998] = 2'd0; rom[999] = 2'd1; rom[1000] = 2'd1; rom[1001] = 2'd1; rom[1002] = 2'd1; rom[1003] = 2'd1; rom[1004] = 2'd0; rom[1005] = 2'd0; rom[1006] = 2'd3; rom[1007] = 2'd1;
        rom[1008] = 2'd1; rom[1009] = 2'd1; rom[1010] = 2'd1; rom[1011] = 2'd1; rom[1012] = 2'd1; rom[1013] = 2'd1; rom[1014] = 2'd1; rom[1015] = 2'd1; rom[1016] = 2'd1; rom[1017] = 2'd1; rom[1018] = 2'd1; rom[1019] = 2'd1; rom[1020] = 2'd1; rom[1021] = 2'd1; rom[1022] = 2'd1; rom[1023] = 2'd1;
    end

    // Synchronous Dual-Port Read (infers M9K Block RAM on Cyclone IV)
    always @(posedge clk) begin
        data_a <= rom[{maze_sel, addr_a}];
        data_b <= rom[{maze_sel, addr_b}];
    end

    // Start and Goal coordinates per maze
    always @(*) begin
        case (maze_sel)
            2'd0: begin start_addr = 8'h11; goal_addr = 8'hEE; end // (1,1) -> (14,14)
            2'd1: begin start_addr = 8'h11; goal_addr = 8'hEE; end // (1,1) -> (14,14)
            2'd2: begin start_addr = 8'h11; goal_addr = 8'h95; end // (1,1) -> (9,5)
            2'd3: begin start_addr = 8'h11; goal_addr = 8'hEE; end // (1,1) -> (14,14)
            default: begin start_addr = 8'h11; goal_addr = 8'hEE; end
        endcase
    end

endmodule

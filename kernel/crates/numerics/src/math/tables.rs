//! The tables and constants the elementary functions read, as literals: every value a loop, a series or an
//! economization derives at compile time ([`super::constants`] and the modules of the functions, the items named
//! `…_DERIVED`), written out as the bits of its numbers: [`number`] of the bits of an `f64` in hexadecimal, and words
//! of 64 bits in hexadecimal, both in groups of four digits. A literal has exactly the value of its derivation, the
//! sign of a zero and the last bit included.
//!
//! The functions are `#[inline]`, so every crate that calls one compiles its body and evaluates the constants it reads:
//! these literals, a copy of numbers, and none of the derivations. The derivations stay the source of the values: when
//! this crate compiles, every literal is compared bit for bit with its derivation, and a difference fails the
//! compilation (`checked!`). A value that one expression of these gives (π as twice π/2, 128 / ln 2) stays that
//! expression where it is used.
//!
//! When a derivation changes, this crate does not compile until its literal is replaced. The build of this crate's own
//! tests leaves the comparison to the test `every_literal_is_its_derivation`, which fails with the literal of every
//! derivation that differs, ready to replace it (`cargo test -p pm-numerics --lib every_literal`).

use super::constants::{
    ATAN_NODES, ATAN_TAYLOR_DERIVED, BINARY_DERIVED, DECIMAL_DERIVED, EXP_TABLE_SIZE, HALF_PI_DERIVED,
    HALF_PI_PIECES_DERIVED, HALF_PI_TAIL_DERIVED, INVERSE_LN_2_DERIVED, LN_2_DOUBLE_DERIVED, LN_2_PIECES_DERIVED,
    LOG_MIDDLES_DERIVED, LOG_TABLE_SIZE, LogBase, NATURAL_DERIVED, TWO_OVER_PI_DERIVED, TWO_OVER_PI_WORDS,
    TWO_TO_FRACTIONS_DERIVED, Taylor,
};
use super::exponential::{EXPONENTIAL_DERIVED, LOGARITHM_DERIVED, LOGARITHM_NEAR_ONE_DERIVED};
use super::inverse::ASIN_RATIONAL_DERIVED;
use super::root::{CBRT_MIDDLES_DERIVED, CBRT_TABLE_DERIVED, CBRT_TABLE_SIZE, CUBE_ROOT_DERIVED};
use super::trigonometric::{COSINE_DERIVED, SINE_DERIVED};

/// The bits of 2/π after the binary point, 64 per word, the first word holding the bits of 2⁻¹ to 2⁻⁶⁴: computed by
/// [`TWO_OVER_PI_DERIVED`], a long division by π from Machin's series in integers of many words. Equal to it in every
/// bit, by the check of this module.
pub(super) const TWO_OVER_PI: [u64; TWO_OVER_PI_WORDS] = [
    0xA2F9_836E_4E44_1529,
    0xFC27_57D1_F534_DDC0,
    0xDB62_9599_3C43_9041,
    0xFE51_63AB_DEBB_C561,
    0xB724_6E3A_424D_D2E0,
    0x0649_2EEA_09D1_921C,
    0xFE1D_EB1C_B129_A73E,
    0xE882_35F5_2EBB_4484,
    0xE99C_7026_B45F_7E41,
    0x3991_D639_8353_39F4,
    0x9C84_5F8B_BDF9_283B,
    0x1FF8_97FF_DE05_980F,
    0xEF2F_118B_5A0A_6D1F,
    0x6D36_7ECF_27CB_09B7,
    0x4F46_3F66_9E5F_EA2D,
    0x7527_BAC7_EBE5_F17B,
    0x3D07_39F7_8A52_92EA,
    0x6BFB_5FB1_1F8D_5D08,
    0x5603_3046_FC7B_6BAB,
    0xF0CF_BC20_9AF4_361D,
];

/// π/2 as a double-double: computed by [`HALF_PI_DERIVED`] from Machin's series in integers of many words. Equal to it
/// in every bit, by the check of this module.
pub(super) const HALF_PI: (f64, f64) = (number(0x3FF9_21FB_5444_2D18), number(0x3C91_A626_3314_5C06));

/// π/2 in four pieces for the reduction of a medium angle, the first three of 33 bits: computed by
/// [`HALF_PI_PIECES_DERIVED`], the bits of π from Machin's series cut into pieces. Equal to it in every bit, by the
/// check of this module.
pub(super) const HALF_PI_PIECES: [f64; 4] = [
    number(0x3FF9_21FB_5440_0000),
    number(0x3DD0_B461_1A60_0000),
    number(0x3BA3_198A_2E00_0000),
    number(0x397B_839A_2520_49C0),
];

/// π/2 less the first piece of [`HALF_PI_PIECES`], to 53 bits: computed by [`HALF_PI_TAIL_DERIVED`] from the same bits
/// of π. Equal to it in every bit, by the check of this module.
pub(super) const HALF_PI_TAIL: f64 = number(0x3DD0_B461_1A62_6330);

/// The coefficients of the sine kernel: computed by [`SINE_DERIVED`], the Taylor series of the sine economized over the
/// interval of the kernel. Equal to it in every bit, by the check of this module.
pub(super) const SINE: [f64; 6] = [
    number(0xBFC5_5555_5555_5555),
    number(0x3F81_1111_1111_0BA5),
    number(0xBF2A_01A0_19E8_0992),
    number(0x3EC7_1DE3_7928_B7AC),
    number(0xBE5A_E600_6D66_5F75),
    number(0x3DE5_E099_86E5_1C0E),
];

/// The coefficients of the cosine kernel: computed by [`COSINE_DERIVED`], the Taylor series of the cosine economized
/// over the interval of the kernel. Equal to it in every bit, by the check of this module.
pub(super) const COSINE: [f64; 6] = [
    number(0x3FA5_5555_5555_5555),
    number(0xBF56_C16C_16C1_6960),
    number(0x3EFA_01A0_19F4_D253),
    number(0xBE92_7E4F_A15D_87B9),
    number(0x3E21_EEB6_6D0E_B86B),
    number(0xBDA9_07C2_06DE_2EC9),
];

/// ln 2 as a double-double: computed by [`LN_2_DOUBLE_DERIVED`] from the series of 2 artanh(1/3) in integers of many
/// words. Equal to it in every bit, by the check of this module.
pub(super) const LN_2_DOUBLE: (f64, f64) = (number(0x3FE6_2E42_FEFA_39EF), number(0x3C7A_BC9E_3B39_803C));

/// ln 2 in two pieces for the reduction of an exponent, the first of 32 bits: computed by [`LN_2_PIECES_DERIVED`] from
/// the same bits of ln 2. Equal to it in every bit, by the check of this module.
pub(super) const LN_2_PIECES: [f64; 2] = [number(0x3FE6_2E42_FEE0_0000), number(0x3DEA_39EF_3579_3C76)];

/// 1 / ln 2 as a double-double: computed by [`INVERSE_LN_2_DERIVED`], a long division by the bits of ln 2. Equal to it
/// in every bit, by the check of this module.
pub(super) const INVERSE_LN_2: (f64, f64) = (number(0x3FF7_1547_652B_82FE), number(0x3C77_77D0_FFDA_0D20));

/// 2^(j/128) for j = 0 … 127 as double-doubles: computed by [`TWO_TO_FRACTIONS_DERIVED`], the Taylor series of e^(j ·
/// ln 2 / 128) in double-double arithmetic. Equal to it in every bit, by the check of this module.
pub(super) const TWO_TO_FRACTIONS: [(f64, f64); EXP_TABLE_SIZE] = [
    (number(0x3FF0_0000_0000_0000), number(0x0000_0000_0000_0000)),
    (number(0x3FF0_163D_A9FB_3335), number(0x3C9B_6129_9AB8_CDB9)),
    (number(0x3FF0_2C9A_3E77_8061), number(0xBC71_9083_535B_085A)),
    (number(0x3FF0_4315_E86E_7F85), number(0xBC90_A31C_1977_C96E)),
    (number(0x3FF0_59B0_D315_8574), number(0x3C8D_73E2_A475_B465)),
    (number(0x3FF0_706B_29DD_F6DE), number(0xBC8C_91DF_E2B1_3C22)),
    (number(0x3FF0_8745_1875_9BC8), number(0x3C61_86BE_4BB2_8501)),
    (number(0x3FF0_9E3E_CAC6_F383), number(0x3C91_4878_1831_6136)),
    (number(0x3FF0_B558_6CF9_890F), number(0x3C98_A62E_4ADC_6108)),
    (number(0x3FF0_CC92_2B72_47F7), number(0x3C90_1EDC_16E2_4F73)),
    (number(0x3FF0_E3EC_32D3_D1A2), number(0x3C40_3A17_27C5_7B2A)),
    (number(0x3FF0_FB66_AFFE_D31B), number(0xBC6B_9BED_C44E_BD82)),
    (number(0x3FF1_1301_D012_5B51), number(0xBC96_C510_3944_9B3C)),
    (number(0x3FF1_2ABD_C06C_31CC), number(0xBC51_B514_B36C_A5B7)),
    (number(0x3FF1_429A_AEA9_2DE0), number(0xBC93_2FBF_9AF1_369F)),
    (number(0x3FF1_5A98_C8A5_8E51), number(0x3C82_406A_B9EE_AB07)),
    (number(0x3FF1_72B8_3C7D_517B), number(0xBC81_9041_B9D7_8A78)),
    (number(0x3FF1_8AF9_388C_8DEA), number(0xBC91_1023_D197_0F6B)),
    (number(0x3FF1_A35B_EB6F_CB75), number(0x3C8E_5B4C_7B49_68E5)),
    (number(0x3FF1_BBE0_8404_5CD4), number(0xBC99_5386_352E_F607)),
    (number(0x3FF1_D487_3168_B9AA), number(0x3C9E_016E_00A2_643D)),
    (number(0x3FF1_ED50_22FC_D91D), number(0xBC91_DF98_027B_B78A)),
    (number(0x3FF2_063B_8862_8CD6), number(0x3C8D_C775_814A_8494)),
    (number(0x3FF2_1F49_917D_DC96), number(0x3C82_A97E_9494_A5EB)),
    (number(0x3FF2_387A_6E75_6238), number(0x3C99_B07E_B6C7_0572)),
    (number(0x3FF2_51CE_4FB2_A63F), number(0x3C8A_C155_BEF4_F4A1)),
    (number(0x3FF2_6B45_65E2_7CDD), number(0x3C82_BD33_9940_E9D7)),
    (number(0x3FF2_84DF_E1F5_6381), number(0xBC9A_4C3A_8C3F_0D7E)),
    (number(0x3FF2_9E9D_F51F_DEE1), number(0x3C86_12E8_AFAD_1250)),
    (number(0x3FF2_B87F_D0DA_D990), number(0xBC41_0ADC_D638_1AF5)),
    (number(0x3FF2_D285_A6E4_030B), number(0x3C90_0247_54DB_41D5)),
    (number(0x3FF2_ECAF_A93E_2F56), number(0x3C71_CA0F_45D5_2385)),
    (number(0x3FF3_06FE_0A31_B715), number(0x3C86_F46A_D231_82E5)),
    (number(0x3FF3_2170_FC4C_D831), number(0x3C8A_9CE7_8E18_047A)),
    (number(0x3FF3_3C08_B264_16FF), number(0x3C93_2721_8436_59A7)),
    (number(0x3FF3_56C5_5F92_9FF1), number(0xBC8B_5CEE_5C4E_462B)),
    (number(0x3FF3_71A7_373A_A9CB), number(0xBC96_3AEA_BF42_EAE3)),
    (number(0x3FF3_8CAE_6D05_D866), number(0xBC9E_958D_3C99_04BF)),
    (number(0x3FF3_A7DB_34E5_9FF7), number(0xBC75_E436_D661_F5EB)),
    (number(0x3FF3_C32D_C313_A8E5), number(0xBC9E_FFF8_375D_29C2)),
    (number(0x3FF3_DEA6_4C12_3422), number(0x3C8A_DA09_11F0_9EB9)),
    (number(0x3FF3_FA45_04AC_801C), number(0xBC97_D023_F956_F9F3)),
    (number(0x3FF4_160A_21F7_2E2A), number(0xBC5E_F369_1C30_9269)),
    (number(0x3FF4_31F5_D950_A897), number(0xBC81_C7DD_E35F_799F)),
    (number(0x3FF4_4E08_6061_892D), number(0x3C48_9B7A_04EF_80F1)),
    (number(0x3FF4_6A41_ED1D_0057), number(0x3C9C_944B_D164_8A76)),
    (number(0x3FF4_86A2_B5C1_3CD0), number(0x3C73_C1A3_B690_62EA)),
    (number(0x3FF4_A32A_F0D7_D3DE), number(0x3C99_CB62_F3D1_BE54)),
    (number(0x3FF4_BFDA_D536_2A27), number(0x3C7D_4397_AFEC_42E2)),
    (number(0x3FF4_DCB2_99FD_DD0D), number(0x3C98_ECDB_BC6A_782F)),
    (number(0x3FF4_F9B2_769D_2CA7), number(0xBC94_B309_D259_57E5)),
    (number(0x3FF5_16DA_A2CF_6642), number(0xBC8F_7685_69BD_93EE)),
    (number(0x3FF5_342B_569D_4F82), number(0xBC80_7ABE_1DB1_3CB4)),
    (number(0x3FF5_51A4_CA5D_920F), number(0xBC8D_689C_EFED_E598)),
    (number(0x3FF5_6F47_36B5_27DA), number(0x3C99_BB2C_011D_93AD)),
    (number(0x3FF5_8D12_D497_C7FD), number(0x3C82_95E1_5B9A_1DE2)),
    (number(0x3FF5_AB07_DD48_5429), number(0x3C96_324C_0546_47AE)),
    (number(0x3FF5_C926_8A59_46B7), number(0x3C3C_4B1B_8169_8637)),
    (number(0x3FF5_E76F_15AD_2148), number(0x3C9B_A6F9_3080_E65F)),
    (number(0x3FF6_05E1_B976_DC09), number(0xBC93_E242_9B56_DE46)),
    (number(0x3FF6_247E_B03A_5585), number(0xBC93_83C1_7E40_B496)),
    (number(0x3FF6_4346_34CC_C320), number(0xBC8C_483C_759D_8933)),
    (number(0x3FF6_6238_8255_2225), number(0xBC9B_B609_8759_1C33)),
    (number(0x3FF6_8155_D44C_A973), number(0x3C60_38AE_44F7_3E64)),
    (number(0x3FF6_A09E_667F_3BCD), number(0xBC9B_DD34_13B2_6455)),
    (number(0x3FF6_C012_750B_DABF), number(0xBC72_8956_67FF_0B10)),
    (number(0x3FF6_DFB2_3C65_1A2F), number(0xBC6B_BE3A_683C_88A6)),
    (number(0x3FF6_FF7D_F951_9484), number(0xBC88_3C0F_2586_0EF7)),
    (number(0x3FF7_1F75_E8EC_5F74), number(0xBC81_6E47_8688_7A9A)),
    (number(0x3FF7_3F9A_48A5_8174), number(0xBC90_A8D9_6C65_D53E)),
    (number(0x3FF7_5FEB_5642_67C9), number(0xBC90_2459_5731_6DD2)),
    (number(0x3FF7_8069_4FDE_5D3F), number(0x3C98_66B8_0A02_162C)),
    (number(0x3FF7_A114_73EB_0187), number(0xBC84_1577_EE04_992B)),
    (number(0x3FF7_C1ED_0130_C132), number(0x3C9F_124C_D116_4DD6)),
    (number(0x3FF7_E2F3_36CF_4E62), number(0x3C70_5D02_BA15_797E)),
    (number(0x3FF8_0427_543E_1A12), number(0xBC92_7C86_626D_9729)),
    (number(0x3FF8_2589_994C_CE13), number(0xBC9D_4C1D_D415_32DB)),
    (number(0x3FF8_471A_4623_C7AD), number(0xBC88_D684_A341_CDFB)),
    (number(0x3FF8_68D9_9B44_92ED), number(0xBC9F_C6F8_9BD4_F6BC)),
    (number(0x3FF8_8AC7_D98A_6699), number(0x3C99_94C2_F37C_B537)),
    (number(0x3FF8_ACE5_422A_A0DB), number(0x3C96_E9F1_5686_4B27)),
    (number(0x3FF8_CF32_16B5_448C), number(0xBC70_D55E_32E9_E3AE)),
    (number(0x3FF8_F1AE_9915_7736), number(0x3C85_CC13_A2E3_976B)),
    (number(0x3FF9_145B_0B91_FFC6), number(0xBC9D_D679_2E58_2524)),
    (number(0x3FF9_3737_B0CD_C5E5), number(0xBC67_5FC7_81B5_7ED4)),
    (number(0x3FF9_5A44_CBC8_520F), number(0xBC76_4B7C_96A5_F03B)),
    (number(0x3FF9_7D82_9FDE_4E50), number(0xBC9D_185B_7C1B_85D1)),
    (number(0x3FF9_A0F1_70CA_07BA), number(0xBC91_73BD_91CE_E633)),
    (number(0x3FF9_C491_82A3_F090), number(0x3C7C_7C46_B071_F2B6)),
    (number(0x3FF9_E863_19E3_2323), number(0x3C78_24CA_78E6_4C6F)),
    (number(0x3FFA_0C66_7B5D_E565), number(0xBC93_5949_5D1C_D532)),
    (number(0x3FFA_309B_EC4A_2D33), number(0x3C96_305C_7DDC_36AD)),
    (number(0x3FFA_5503_B23E_255D), number(0xBC9D_2F6E_DB8D_41E2)),
    (number(0x3FFA_799E_1330_B358), number(0x3C9B_CB7E_CAC5_63C6)),
    (number(0x3FFA_9E6B_5579_FDBF), number(0x3C90_FAC9_0EF7_FD30)),
    (number(0x3FFA_C36B_BFD3_F37A), number(0xBC8F_9234_CAE7_6CD3)),
    (number(0x3FFA_E89F_995A_D3AD), number(0x3C97_A1CD_345D_CC80)),
    (number(0x3FFB_0E07_298D_B666), number(0xBC9B_DEF5_4C80_E427)),
    (number(0x3FFB_33A2_B84F_15FB), number(0xBC62_805E_3084_D6F7)),
    (number(0x3FFB_5972_8DE5_593A), number(0xBC9C_71DF_BBBA_6DE4)),
    (number(0x3FFB_7F76_F2FB_5E47), number(0xBC75_584F_7E54_AC44)),
    (number(0x3FFB_A5B0_30A1_064A), number(0xBC9E_FCD3_0E54_2930)),
    (number(0x3FFB_CC1E_904B_C1D2), number(0x3C82_3DD0_7A2D_9E81)),
    (number(0x3FFB_F2C2_5BD7_1E09), number(0xBC9E_FDCA_3F6B_9C76)),
    (number(0x3FFC_199B_DD85_529C), number(0x3C81_1065_8950_48D8)),
    (number(0x3FFC_40AB_5FFF_D07A), number(0x3C9B_4537_E083_C60B)),
    (number(0x3FFC_67F1_2E57_D14B), number(0x3C92_884D_FF48_3CAA)),
    (number(0x3FFC_8F6D_9406_E7B5), number(0x3C71_ACBC_4880_5C48)),
    (number(0x3FFC_B720_DCEF_9069), number(0x3C75_03CB_D1E9_49D8)),
    (number(0x3FFC_DF0B_555D_C3FA), number(0xBC8D_D83B_5382_9D77)),
    (number(0x3FFD_072D_4A07_897C), number(0xBC9C_BC37_4379_7AA2)),
    (number(0x3FFD_2F87_080D_89F2), number(0xBC9D_487B_719D_857B)),
    (number(0x3FFD_5818_DCFB_A487), number(0x3C82_ED02_D75B_36FF)),
    (number(0x3FFD_80E3_16C9_8398), number(0xBC91_1EC1_8BED_DFE8)),
    (number(0x3FFD_A9E6_03DB_3285), number(0x3C9C_2300_696D_B534)),
    (number(0x3FFD_D321_F301_B460), number(0x3C92_DA57_78F0_18C4)),
    (number(0x3FFD_FC97_337B_9B5F), number(0xBC91_A5CD_4F18_4B59)),
    (number(0x3FFE_2646_14F5_A129), number(0xBC97_B627_817A_1496)),
    (number(0x3FFE_502E_E78B_3FF6), number(0x3C83_9E89_80A9_CC8D)),
    (number(0x3FFE_7A51_FBC7_4C83), number(0x3C92_D522_CA0C_8DE0)),
    (number(0x3FFE_A4AF_A2A4_90DA), number(0xBC9E_9C23_179C_2895)),
    (number(0x3FFE_CF48_2D8E_67F1), number(0xBC9C_93F3_B411_AD8C)),
    (number(0x3FFE_FA1B_EE61_5A27), number(0x3C9D_C7F4_86A4_B6AE)),
    (number(0x3FFF_252B_376B_BA97), number(0x3C93_A1A5_BF0D_8E40)),
    (number(0x3FFF_5076_5B6E_4540), number(0x3C99_D3E1_2DD8_A18B)),
    (number(0x3FFF_7BFD_AD9C_BE14), number(0xBC9D_BB12_D006_3509)),
    (number(0x3FFF_A7C1_819E_90D8), number(0x3C87_4853_F3A5_9318)),
    (number(0x3FFF_D3C2_2B8F_71F1), number(0x3C62_EB74_9665_79EF)),
];

/// The polynomial of the exponential after the reduction by the table: computed by [`EXPONENTIAL_DERIVED`], the Taylor
/// series of e^r economized over the interval of the remainder. Equal to it in every bit, by the check of this module.
pub(super) const EXPONENTIAL: [f64; 4] = [
    number(0x3FDF_FFFF_FFFF_FF51),
    number(0x3FC5_5555_5555_54D8),
    number(0x3FA5_5555_AE8E_1F8C),
    number(0x3F81_1111_50CB_EA94),
];

/// Per interval of [1, 2) of width 1/128 its middle and the reciprocal of the middle: computed by
/// [`LOG_MIDDLES_DERIVED`], one division each. Equal to it in every bit, by the check of this module.
pub(super) const LOG_MIDDLES: [(f64, f64); LOG_TABLE_SIZE] = [
    (number(0x3FF0_1000_0000_0000), number(0x3FEF_E01F_E01F_E020)),
    (number(0x3FF0_3000_0000_0000), number(0x3FEF_A11C_AA01_FA12)),
    (number(0x3FF0_5000_0000_0000), number(0x3FEF_6310_ACA0_DBB5)),
    (number(0x3FF0_7000_0000_0000), number(0x3FEF_25F6_4423_0AB5)),
    (number(0x3FF0_9000_0000_0000), number(0x3FEE_E9C7_F845_8E02)),
    (number(0x3FF0_B000_0000_0000), number(0x3FEE_AE80_7ABA_01EB)),
    (number(0x3FF0_D000_0000_0000), number(0x3FEE_741A_A597_50E4)),
    (number(0x3FF0_F000_0000_0000), number(0x3FEE_3A91_79DC_1A73)),
    (number(0x3FF1_1000_0000_0000), number(0x3FEE_01E0_1E01_E01E)),
    (number(0x3FF1_3000_0000_0000), number(0x3FED_CA01_DCA0_1DCA)),
    (number(0x3FF1_5000_0000_0000), number(0x3FED_92F2_231E_7F8A)),
    (number(0x3FF1_7000_0000_0000), number(0x3FED_5CAC_8075_72B2)),
    (number(0x3FF1_9000_0000_0000), number(0x3FED_272C_A3FC_5B1A)),
    (number(0x3FF1_B000_0000_0000), number(0x3FEC_F26E_5C44_BFC6)),
    (number(0x3FF1_D000_0000_0000), number(0x3FEC_BE6D_9601_CBE7)),
    (number(0x3FF1_F000_0000_0000), number(0x3FEC_8B26_5AFB_8A42)),
    (number(0x3FF2_1000_0000_0000), number(0x3FEC_5894_D10D_4986)),
    (number(0x3FF2_3000_0000_0000), number(0x3FEC_26B5_392E_A01C)),
    (number(0x3FF2_5000_0000_0000), number(0x3FEB_F583_EE86_8D8B)),
    (number(0x3FF2_7000_0000_0000), number(0x3FEB_C4FD_6588_3E7B)),
    (number(0x3FF2_9000_0000_0000), number(0x3FEB_951E_2B18_FF23)),
    (number(0x3FF2_B000_0000_0000), number(0x3FEB_65E2_E3BE_EE05)),
    (number(0x3FF2_D000_0000_0000), number(0x3FEB_3748_4AD8_06CE)),
    (number(0x3FF2_F000_0000_0000), number(0x3FEB_094B_31D9_22A4)),
    (number(0x3FF3_1000_0000_0000), number(0x3FEA_DBE8_7F94_905E)),
    (number(0x3FF3_3000_0000_0000), number(0x3FEA_AF1D_2F87_EBFD)),
    (number(0x3FF3_5000_0000_0000), number(0x3FEA_82E6_5130_E159)),
    (number(0x3FF3_7000_0000_0000), number(0x3FEA_5741_0768_8A4A)),
    (number(0x3FF3_9000_0000_0000), number(0x3FEA_2C2A_87C5_1CA0)),
    (number(0x3FF3_B000_0000_0000), number(0x3FEA_01A0_1A01_A01A)),
    (number(0x3FF3_D000_0000_0000), number(0x3FE9_D79F_176B_682D)),
    (number(0x3FF3_F000_0000_0000), number(0x3FE9_AE24_EA55_10DA)),
    (number(0x3FF4_1000_0000_0000), number(0x3FE9_852F_0D8E_C0FF)),
    (number(0x3FF4_3000_0000_0000), number(0x3FE9_5CBB_0BE3_77AE)),
    (number(0x3FF4_5000_0000_0000), number(0x3FE9_34C6_7F9B_2CE6)),
    (number(0x3FF4_7000_0000_0000), number(0x3FE9_0D4F_1201_90D5)),
    (number(0x3FF4_9000_0000_0000), number(0x3FE8_E652_7AF1_373F)),
    (number(0x3FF4_B000_0000_0000), number(0x3FE8_BFCE_8062_FF3A)),
    (number(0x3FF4_D000_0000_0000), number(0x3FE8_99C0_F601_899C)),
    (number(0x3FF4_F000_0000_0000), number(0x3FE8_7427_BCC0_92B9)),
    (number(0x3FF5_1000_0000_0000), number(0x3FE8_4F00_C278_0614)),
    (number(0x3FF5_3000_0000_0000), number(0x3FE8_2A4A_0182_A4A0)),
    (number(0x3FF5_5000_0000_0000), number(0x3FE8_0601_8060_1806)),
    (number(0x3FF5_7000_0000_0000), number(0x3FE7_E225_515A_4F1D)),
    (number(0x3FF5_9000_0000_0000), number(0x3FE7_BEB3_922E_017C)),
    (number(0x3FF5_B000_0000_0000), number(0x3FE7_9BAA_6BB6_398B)),
    (number(0x3FF5_D000_0000_0000), number(0x3FE7_7908_119A_C60D)),
    (number(0x3FF5_F000_0000_0000), number(0x3FE7_56CA_C201_756D)),
    (number(0x3FF6_1000_0000_0000), number(0x3FE7_34F0_C541_FE8D)),
    (number(0x3FF6_3000_0000_0000), number(0x3FE7_1378_6D9C_7C09)),
    (number(0x3FF6_5000_0000_0000), number(0x3FE6_F260_16F2_6017)),
    (number(0x3FF6_7000_0000_0000), number(0x3FE6_D1A6_2681_C861)),
    (number(0x3FF6_9000_0000_0000), number(0x3FE6_B149_0AA3_1A3D)),
    (number(0x3FF6_B000_0000_0000), number(0x3FE6_9147_3A88_D0C0)),
    (number(0x3FF6_D000_0000_0000), number(0x3FE6_719F_3601_671A)),
    (number(0x3FF6_F000_0000_0000), number(0x3FE6_524F_853B_4AA3)),
    (number(0x3FF7_1000_0000_0000), number(0x3FE6_3356_B88A_C0DE)),
    (number(0x3FF7_3000_0000_0000), number(0x3FE6_14B3_6831_AE94)),
    (number(0x3FF7_5000_0000_0000), number(0x3FE5_F664_3429_2DFC)),
    (number(0x3FF7_7000_0000_0000), number(0x3FE5_D867_C3EC_E2A5)),
    (number(0x3FF7_9000_0000_0000), number(0x3FE5_BABC_C647_FA91)),
    (number(0x3FF7_B000_0000_0000), number(0x3FE5_9D61_F123_CCAA)),
    (number(0x3FF7_D000_0000_0000), number(0x3FE5_8056_0158_0560)),
    (number(0x3FF7_F000_0000_0000), number(0x3FE5_6397_BA7C_52E2)),
    (number(0x3FF8_1000_0000_0000), number(0x3FE5_4725_E6BB_82FE)),
    (number(0x3FF8_3000_0000_0000), number(0x3FE5_2AFF_56A8_054B)),
    (number(0x3FF8_5000_0000_0000), number(0x3FE5_0F22_E111_C4C5)),
    (number(0x3FF8_7000_0000_0000), number(0x3FE4_F38F_62DD_4C9B)),
    (number(0x3FF8_9000_0000_0000), number(0x3FE4_D843_BEDC_2C4C)),
    (number(0x3FF8_B000_0000_0000), number(0x3FE4_BD3E_DDA6_8FE1)),
    (number(0x3FF8_D000_0000_0000), number(0x3FE4_A27F_AD76_014A)),
    (number(0x3FF8_F000_0000_0000), number(0x3FE4_8805_2201_4880)),
    (number(0x3FF9_1000_0000_0000), number(0x3FE4_6DCE_3459_6066)),
    (number(0x3FF9_3000_0000_0000), number(0x3FE4_53D9_E2C7_76CA)),
    (number(0x3FF9_5000_0000_0000), number(0x3FE4_3A27_30AB_EE4D)),
    (number(0x3FF9_7000_0000_0000), number(0x3FE4_20B5_265E_5951)),
    (number(0x3FF9_9000_0000_0000), number(0x3FE4_0782_D10E_6566)),
    (number(0x3FF9_B000_0000_0000), number(0x3FE3_EE8F_42A5_AF07)),
    (number(0x3FF9_D000_0000_0000), number(0x3FE3_D5D9_91AA_75C6)),
    (number(0x3FF9_F000_0000_0000), number(0x3FE3_BD60_D923_2955)),
    (number(0x3FFA_1000_0000_0000), number(0x3FE3_A524_387A_C822)),
    (number(0x3FFA_3000_0000_0000), number(0x3FE3_8D22_D366_088E)),
    (number(0x3FFA_5000_0000_0000), number(0x3FE3_755B_D1C9_45EE)),
    (number(0x3FFA_7000_0000_0000), number(0x3FE3_5DCE_5F9F_2AF8)),
    (number(0x3FFA_9000_0000_0000), number(0x3FE3_4679_ACE0_1346)),
    (number(0x3FFA_B000_0000_0000), number(0x3FE3_2F5C_ED6A_1DFA)),
    (number(0x3FFA_D000_0000_0000), number(0x3FE3_1877_58E9_EBB6)),
    (number(0x3FFA_F000_0000_0000), number(0x3FE3_01C8_2AC4_0260)),
    (number(0x3FFB_1000_0000_0000), number(0x3FE2_EB4E_A1FE_D14B)),
    (number(0x3FFB_3000_0000_0000), number(0x3FE2_D50A_012D_50A0)),
    (number(0x3FFB_5000_0000_0000), number(0x3FE2_BEF9_8E5A_3711)),
    (number(0x3FFB_7000_0000_0000), number(0x3FE2_A91C_92F3_C105)),
    (number(0x3FFB_9000_0000_0000), number(0x3FE2_9372_5BB8_04A5)),
    (number(0x3FFB_B000_0000_0000), number(0x3FE2_7DFA_38A1_CE4D)),
    (number(0x3FFB_D000_0000_0000), number(0x3FE2_68B3_7CD6_0127)),
    (number(0x3FFB_F000_0000_0000), number(0x3FE2_539D_7E91_77B2)),
    (number(0x3FFC_1000_0000_0000), number(0x3FE2_3EB7_9717_605B)),
    (number(0x3FFC_3000_0000_0000), number(0x3FE2_2A01_22A0_122A)),
    (number(0x3FFC_5000_0000_0000), number(0x3FE2_1579_8048_55E6)),
    (number(0x3FFC_7000_0000_0000), number(0x3FE2_0120_1201_2012)),
    (number(0x3FFC_9000_0000_0000), number(0x3FE1_ECF4_3C7F_B84C)),
    (number(0x3FFC_B000_0000_0000), number(0x3FE1_D8F5_672E_4ABD)),
    (number(0x3FFC_D000_0000_0000), number(0x3FE1_C522_FC1C_E059)),
    (number(0x3FFC_F000_0000_0000), number(0x3FE1_B17C_67F2_BAE3)),
    (number(0x3FFD_1000_0000_0000), number(0x3FE1_9E01_19E0_119E)),
    (number(0x3FFD_3000_0000_0000), number(0x3FE1_8AB0_8390_2BDB)),
    (number(0x3FFD_5000_0000_0000), number(0x3FE1_778A_191B_D684)),
    (number(0x3FFD_7000_0000_0000), number(0x3FE1_648D_50FC_3201)),
    (number(0x3FFD_9000_0000_0000), number(0x3FE1_51B9_A3FD_D5C9)),
    (number(0x3FFD_B000_0000_0000), number(0x3FE1_3F0E_8D34_4724)),
    (number(0x3FFD_D000_0000_0000), number(0x3FE1_2C8B_89ED_C0AC)),
    (number(0x3FFD_F000_0000_0000), number(0x3FE1_1A30_19A7_4826)),
    (number(0x3FFE_1000_0000_0000), number(0x3FE1_07FB_BE01_1080)),
    (number(0x3FFE_3000_0000_0000), number(0x3FE0_F5ED_FAB3_25A2)),
    (number(0x3FFE_5000_0000_0000), number(0x3FE0_E406_5582_6011)),
    (number(0x3FFE_7000_0000_0000), number(0x3FE0_D244_5635_9E3A)),
    (number(0x3FFE_9000_0000_0000), number(0x3FE0_C0A7_868B_4171)),
    (number(0x3FFE_B000_0000_0000), number(0x3FE0_AF2F_722E_ECB5)),
    (number(0x3FFE_D000_0000_0000), number(0x3FE0_9DDB_A6AF_8360)),
    (number(0x3FFE_F000_0000_0000), number(0x3FE0_8CAB_B375_65E2)),
    (number(0x3FFF_1000_0000_0000), number(0x3FE0_7B9F_29B8_EAE2)),
    (number(0x3FFF_3000_0000_0000), number(0x3FE0_6AB5_9C79_12FB)),
    (number(0x3FFF_5000_0000_0000), number(0x3FE0_59EE_A072_7586)),
    (number(0x3FFF_7000_0000_0000), number(0x3FE0_4949_CC16_64C5)),
    (number(0x3FFF_9000_0000_0000), number(0x3FE0_38C6_B782_47FC)),
    (number(0x3FFF_B000_0000_0000), number(0x3FE0_2864_FC77_29E9)),
    (number(0x3FFF_D000_0000_0000), number(0x3FE0_1824_3651_7A37)),
    (number(0x3FFF_F000_0000_0000), number(0x3FE0_0804_0201_0080)),
];

/// The natural logarithm as a base of [`LogBase`]: computed by [`NATURAL_DERIVED`], the logarithms of the middles of
/// [`LOG_MIDDLES`] from the series of artanh in integers of many words. Equal to it in every bit, by the check of this
/// module.
pub(super) const NATURAL: LogBase = LogBase {
    table: [
        (number(0x3F6F_F00A_A000_0000), number(0x3DB5_885E_0250_435B)),
        (number(0x3F87_DC47_6000_0000), number(0xBDAF_BD62_48B6_BB44)),
        (number(0x3F93_CEA4_4400_0000), number(0xBDC7_2B51_6219_6B52)),
        (number(0x3F9B_9FC0_2800_0000), number(0xBDB4_1B9A_010A_E692)),
        (number(0x3FA1_B0D9_8A00_0000), number(0xBDDB_84D0_07A6_BA22)),
        (number(0x3FA5_8A5B_B000_0000), number(0xBDBB_8D95_B9CA_B857)),
        (number(0x3FA9_5C83_0E00_0000), number(0x3DD9_1C7D_6FAD_0740)),
        (number(0x3FAD_276B_8A00_0000), number(0x3DDB_616A_423C_78A6)),
        (number(0x3FB0_7598_3600_0000), number(0xBDD9_C6E3_B3F9_2D66)),
        (number(0x3FB2_53F6_2F00_0000), number(0x3DA4_282D_F1F6_D34E)),
        (number(0x3FB4_2EDC_BF00_0000), number(0xBDD6_6E43_F111_5836)),
        (number(0x3FB6_0658_A900_0000), number(0x3DCB_A861_D8EF_74E2)),
        (number(0x3FB7_DA76_6D00_0000), number(0x3DDE_C4B3_2111_2032)),
        (number(0x3FB9_AB42_4600_0000), number(0x3DC0_19D6_6DF6_61E4)),
        (number(0x3FBB_78C8_2C00_0000), number(0xBDD3_C497_BDEF_0E62)),
        (number(0x3FBD_4313_D600_0000), number(0x3DDB_2CD7_5790_DD95)),
        (number(0x3FBF_0A30_C000_0000), number(0x3DB1_62A6_617C_C971)),
        (number(0x3FC0_6715_1300_0000), number(0xBDDA_D348_EAF3_9B81)),
        (number(0x3FC1_4785_8480_0000), number(0xBDC8_BD53_975D_FB07)),
        (number(0x3FC2_266F_1900_0000), number(0x3DB4_B596_FAA3_DF8C)),
        (number(0x3FC3_03D7_1900_0000), number(0xBDCB_802D_016B_9C7E)),
        (number(0x3FC3_DFC2_B100_0000), number(0xBDC3_39D6_3567_51D0)),
        (number(0x3FC4_BA36_F380_0000), number(0x3DCA_55E5_5A26_06F3)),
        (number(0x3FC5_9338_D980_0000), number(0x3DC8_2085_D345_BAAB)),
        (number(0x3FC6_6ACD_4280_0000), number(0xBDBA_A55E_4240_3938)),
        (number(0x3FC7_40F8_F580_0000), number(0xBDDF_E42D_9B26_4063)),
        (number(0x3FC8_15C0_A180_0000), number(0xBDDE_540A_94BE_4807)),
        (number(0x3FC8_E928_DE80_0000), number(0x3DB0_DA81_54B1_3D73)),
        (number(0x3FC9_BB36_2E80_0000), number(0xBD90_23E5_5143_9C20)),
        (number(0x3FCA_8BEC_FC80_0000), number(0x3DB0_5E31_85CF_21BA)),
        (number(0x3FCB_5B51_9E80_0000), number(0x3DBF_6B48_DD13_FEE1)),
        (number(0x3FCC_2968_5580_0000), number(0x3DB8_3181_4610_8E3B)),
        (number(0x3FCC_F635_4E00_0000), number(0x3DB3_8BB8_91CD_03EB)),
        (number(0x3FCD_C1BC_A080_0000), number(0x3DD5_F63E_B069_8A33)),
        (number(0x3FCE_8C02_5280_0000), number(0x3DD5_2D2F_F48F_E2E3)),
        (number(0x3FCF_550A_5680_0000), number(0xBDDA_4264_7C74_1240)),
        (number(0x3FD0_0E6C_45C0_0000), number(0xBDD2_AFE3_3972_AD20)),
        (number(0x3FD0_71B8_5FC0_0000), number(0x3DCA_B21A_3A2E_0FF3)),
        (number(0x3FD0_D46B_5780_0000), number(0x3DDA_B74B_207D_9038)),
        (number(0x3FD1_3687_0280_0000), number(0x3DD3_A8B0_5ED9_8A64)),
        (number(0x3FD1_980D_2DC0_0000), number(0x3DD4_236F_674F_46C4)),
        (number(0x3FD1_F8FF_9E40_0000), number(0x3DC1_45E5_1B01_0330)),
        (number(0x3FD2_5960_10C0_0000), number(0x3DDF_7639_EF08_93A9)),
        (number(0x3FD2_B930_3AC0_0000), number(0xBDBD_8B6D_896B_5FD8)),
        (number(0x3FD3_1871_C940_0000), number(0x3DD4_4184_FAB9_4CED)),
        (number(0x3FD3_7726_62C0_0000), number(0xBD63_D286_D58A_7604)),
        (number(0x3FD3_D54F_A5C0_0000), number(0x3D9F_70F8_7366_8E58)),
        (number(0x3FD4_32EF_2A00_0000), number(0x3DB3_A04E_D66C_E8EA)),
        (number(0x3FD4_9006_8040_0000), number(0x3D43_A198_00F2_F83A)),
        (number(0x3FD4_EC97_3280_0000), number(0xBDDF_FD96_50AA_1F66)),
        (number(0x3FD5_48A2_C3C0_0000), number(0xBDD2_2D9D_3033_9EFC)),
        (number(0x3FD5_A42A_B100_0000), number(0xBDC6_603C_C75E_5BEF)),
        (number(0x3FD5_FF30_70C0_0000), number(0xBDD8_6C2C_378C_1DF6)),
        (number(0x3FD6_59B5_7300_0000), number(0x3DAF_0F94_0ED8_57C7)),
        (number(0x3FD6_B3BB_2240_0000), number(0xBDC4_D784_ED42_B667)),
        (number(0x3FD7_0D42_E280_0000), number(0xBDBD_B728_A966_408F)),
        (number(0x3FD7_664E_1240_0000), number(0xBDB8_90C4_FB6A_EB28)),
        (number(0x3FD7_BEDE_0A40_0000), number(0xBDC0_A080_C3C1_E5CC)),
        (number(0x3FD8_16F4_1DC0_0000), number(0xBDDF_2B6A_4A48_F281)),
        (number(0x3FD8_6E91_9A40_0000), number(0xBDC9_E8BF_EC06_4E90)),
        (number(0x3FD8_C5B7_C840_0000), number(0x3DD8_B48A_87D5_2C08)),
        (number(0x3FD9_1C67_EB40_0000), number(0x3DB6_A0F6_1F1F_51DD)),
        (number(0x3FD9_72A3_4100_0000), number(0x3DD3_5158_6970_2749)),
        (number(0x3FD9_C86B_02C0_0000), number(0x3DDC_0862_9BA0_4526)),
        (number(0x3FDA_1DC0_64C0_0000), number(0x3DD5_B995_6404_A1A6)),
        (number(0x3FDA_72A4_9680_0000), number(0xBDD4_2615_E958_94E6)),
        (number(0x3FDA_C718_C240_0000), number(0x3DD8_B0E4_0C0B_1EB8)),
        (number(0x3FDB_1B1E_0EC0_0000), number(0xBDA0_1D24_B770_D3EF)),
        (number(0x3FDB_6EB5_9D40_0000), number(0xBDA8_6513_15B7_99A6)),
        (number(0x3FDB_C1E0_8B00_0000), number(0x3DCB_5A14_84F4_3838)),
        (number(0x3FDC_149F_F100_0000), number(0x3DD5_F026_ACD0_D1BD)),
        (number(0x3FDC_66F4_E400_0000), number(0xBD82_0103_0528_E4B1)),
        (number(0x3FDC_B8E0_7440_0000), number(0x3DCA_F593_FADD_E197)),
        (number(0x3FDD_0A63_AE80_0000), number(0xBDCB_C337_B54C_C7BB)),
        (number(0x3FDD_5B7F_9B00_0000), number(0xBDDD_397C_34F7_CFF1)),
        (number(0x3FDD_AC35_3E40_0000), number(0xBDD3_A6AB_DCF1_9690)),
        (number(0x3FDD_FC85_9900_0000), number(0x3DBB_56D5_01E1_39A0)),
        (number(0x3FDE_4C71_A880_0000), number(0xBDD7_88FB_D330_DB84)),
        (number(0x3FDE_9BFA_6580_0000), number(0x3DD8_61F5_646E_BF1F)),
        (number(0x3FDE_EB20_C640_0000), number(0x3D8B_BE86_B0DC_75F2)),
        (number(0x3FDF_39E5_BC80_0000), number(0x3D91_E5BC_D007_1109)),
        (number(0x3FDF_884A_3700_0000), number(0xBD96_13DD_39D4_6C40)),
        (number(0x3FDF_D64F_2100_0000), number(0xBDC3_D51C_6B6C_2B0B)),
        (number(0x3FE0_11FA_B120_0000), number(0x3DC7_FE28_6043_7502)),
        (number(0x3FE0_389E_EFC0_0000), number(0x3DDC_C676_7855_714D)),
        (number(0x3FE0_5F14_BD20_0000), number(0x3DC9_1670_2A6B_71DD)),
        (number(0x3FE0_855C_8840_0000), number(0x3DD6_8A1C_B82C_1372)),
        (number(0x3FE0_AB76_BEC0_0000), number(0x3DDC_29A3_80A4_DB2B)),
        (number(0x3FE0_D163_CCC0_0000), number(0xBDC8_A520_7DEE_6A6A)),
        (number(0x3FE0_F724_1CA0_0000), number(0xBDC2_DA0A_C57B_BC46)),
        (number(0x3FE1_1CB8_1780_0000), number(0x3DCF_33E1_0238_7AB2)),
        (number(0x3FE1_4220_2520_0000), number(0x3DC0_F513_CA5E_3B6A)),
        (number(0x3FE1_675C_ABA0_0000), number(0x3DD7_4C1C_0739_8FAB)),
        (number(0x3FE1_8C6E_1000_0000), number(0xBDD4_61F3_E89A_EBD4)),
        (number(0x3FE1_B154_B580_0000), number(0xBDB2_EB08_808F_5A3F)),
        (number(0x3FE1_D610_FE60_0000), number(0x3DCD_C00C_213A_B1B2)),
        (number(0x3FE1_FAA3_4B80_0000), number(0x3DCC_2530_302F_71EF)),
        (number(0x3FE2_1F0B_FC60_0000), number(0x3DC6_FBAF_876C_3CDC)),
        (number(0x3FE2_434B_6F40_0000), number(0x3DD0_7267_C428_8E62)),
        (number(0x3FE2_6762_0140_0000), number(0xBDD7_9E40_65AA_55E0)),
        (number(0x3FE2_8B50_0E00_0000), number(0xBDD3_F0FA_A1FB_0303)),
        (number(0x3FE2_AF15_F020_0000), number(0x3DC9_02B4_72C1_9149)),
        (number(0x3FE2_D2B4_0120_0000), number(0x3DDD_B93B_5774_E9B3)),
        (number(0x3FE2_F62A_9960_0000), number(0xBDDE_D573_A4E5_E632)),
        (number(0x3FE3_197A_0FA0_0000), number(0x3DCF_F9A8_758D_23EE)),
        (number(0x3FE3_3CA2_BA40_0000), number(0xBDDA_ECD6_6FCA_2CC8)),
        (number(0x3FE3_5FA4_EDE0_0000), number(0xBDD9_22BF_FB60_AE60)),
        (number(0x3FE3_8280_FE60_0000), number(0xBDCE_1A05_015B_D363)),
        (number(0x3FE3_A537_3E80_0000), number(0xBDA4_2067_363D_DD6E)),
        (number(0x3FE3_C7C8_0000_0000), number(0xBDD1_9BF4_6FA0_36DC)),
        (number(0x3FE3_EA33_9360_0000), number(0x3DD6_5EB7_07B3_74BB)),
        (number(0x3FE4_0C7A_4880_0000), number(0x3D9B_9D24_53C8_B7A0)),
        (number(0x3FE4_2E9C_6DE0_0000), number(0xBD8F_D034_D411_C2CD)),
        (number(0x3FE4_509A_5140_0000), number(0xBDD8_89EB_5F80_EBD7)),
        (number(0x3FE4_7274_3F40_0000), number(0xBDD8_AAA5_9CA4_C3FB)),
        (number(0x3FE4_942A_83A0_0000), number(0x3DB7_E03B_DA18_A88D)),
        (number(0x3FE4_B5BD_6960_0000), number(0xBDD2_3B18_E43D_035F)),
        (number(0x3FE4_D72D_3A40_0000), number(0xBDC8_0BFE_E32B_2BEB)),
        (number(0x3FE4_F87A_3F60_0000), number(0xBDDF_B22E_F465_458E)),
        (number(0x3FE5_19A4_C0C0_0000), number(0xBDC7_2EE6_64CD_ED72)),
        (number(0x3FE5_3AAD_05C0_0000), number(0xBDC9_920D_55C8_B053)),
        (number(0x3FE5_5B93_54C0_0000), number(0xBDD7_E865_86F9_A173)),
        (number(0x3FE5_7C57_F340_0000), number(0xBDD2_1CDE_F4A9_D1DE)),
        (number(0x3FE5_9CFB_2600_0000), number(0xBDC4_5E08_22E5_208B)),
        (number(0x3FE5_BD7D_30E0_0000), number(0x3DCC_71CC_6FE3_69B7)),
        (number(0x3FE5_DDDE_5720_0000), number(0xBDD6_CDB9_1182_E414)),
        (number(0x3FE5_FE1E_DAE0_0000), number(0xBDDC_EDCE_E545_B087)),
        (number(0x3FE6_1E3E_FDA0_0000), number(0x3DC1_919A_5E48_D812)),
    ],
    two: [number(0x3FE6_2E42_FF00_0000), number(0xBDC7_1843_2A1B_0E26)],
    factor: (number(0x3FF0_0000_0000_0000), number(0x0000_0000_0000_0000)),
    natural: true,
};

/// The logarithm to base 2: computed by [`BINARY_DERIVED`], as [`NATURAL`] and times 1 / ln 2. Equal to it in every
/// bit, by the check of this module.
pub(super) const BINARY: LogBase = LogBase {
    table: [
        (number(0x3F77_09C4_7000_0000), number(0xBDC4_2A9C_45A9_3217)),
        (number(0x3F91_3631_1800_0000), number(0xBDB5_A13C_ED12_F965)),
        (number(0x3F9C_9363_BC00_0000), number(0xBDD7_AF07_9999_17F1)),
        (number(0x3FA3_ED30_9400_0000), number(0x3DCA_1689_8809_D2DC)),
        (number(0x3FA9_85BF_C400_0000), number(0xBDD6_D5CD_73EB_E389)),
        (number(0x3FAF_1389_8400_0000), number(0xBDD9_B58C_0BC6_5F29)),
        (number(0x3FB2_4B5B_7E00_0000), number(0x3DB3_5A3C_89A2_CF35)),
        (number(0x3FB5_07B8_3600_0000), number(0x3D89_DDB6_A796_9BDB)),
        (number(0x3FB7_BEEE_9700_0000), number(0xBDD1_D75F_B0EF_9473)),
        (number(0x3FBA_7111_DF00_0000), number(0x3DCA_4249_F5A2_2C0F)),
        (number(0x3FBD_1E34_E300_0000), number(0x3DD6_E0B6_9342_CE3D)),
        (number(0x3FBF_C66A_0F00_0000), number(0x3DA6_0149_209A_68C7)),
        (number(0x3FC1_34E1_B480_0000), number(0x3DB2_0C5B_FE6B_4820)),
        (number(0x3FC2_8429_4B00_0000), number(0x3DAE_98FE_35DA_2AB3)),
        (number(0x3FC3_D114_6D80_0000), number(0x3DCA_8A63_F00B_3710)),
        (number(0x3FC5_1BAB_9080_0000), number(0xBDA6_8DD6_DD3F_DD9F)),
        (number(0x3FC6_63F6_FB00_0000), number(0xBDDB_7674_C199_D63F)),
        (number(0x3FC7_A9FE_C800_0000), number(0xBDD7_D110_8740_D930)),
        (number(0x3FC8_EDCA_E800_0000), number(0x3DDA_95B5_DAE6_A10D)),
        (number(0x3FCA_2F63_2300_0000), number(0x3DD0_5C35_651C_4294)),
        (number(0x3FCB_6ECF_1780_0000), number(0xBDD0_350B_4A09_3999)),
        (number(0x3FCC_AC16_3C80_0000), number(0xBDB1_E46E_D276_6B4F)),
        (number(0x3FCD_E73F_E380_0000), number(0x3DD8_A407_70DF_213A)),
        (number(0x3FCF_2053_3900_0000), number(0x3DD0_4793_A3BA_9534)),
        (number(0x3FD0_2BAB_A240_0000), number(0x3DCA_0CC7_762F_42D9)),
        (number(0x3FD0_C629_7540_0000), number(0x3DD4_2A8E_A4FB_1FA4)),
        (number(0x3FD1_5FA6_76C0_0000), number(0xBDB3_DC02_9A07_1EEB)),
        (number(0x3FD1_F825_F6C0_0000), number(0x3DD8_8E13_2BE8_68D4)),
        (number(0x3FD2_8FAB_35C0_0000), number(0xBDC9_B2F9_39F8_BD2B)),
        (number(0x3FD3_2639_6380_0000), number(0xBDD4_D7CA_651C_1C3F)),
        (number(0x3FD3_BBD3_A0C0_0000), number(0xBDDE_2305_6A7C_F22F)),
        (number(0x3FD4_507C_FEC0_0000), number(0x3DDD_4FC3_94D5_A0A0)),
        (number(0x3FD4_E438_8100_0000), number(0xBDD7_0496_0442_8E3D)),
        (number(0x3FD5_7709_1B40_0000), number(0xBDC9_0E6A_9DF0_FCA6)),
        (number(0x3FD6_08F1_B440_0000), number(0xBDD6_B752_690F_F18B)),
        (number(0x3FD6_99F5_2480_0000), number(0x3DC9_A970_D18A_90A8)),
        (number(0x3FD7_2A16_37C0_0000), number(0x3DC7_8305_2869_B329)),
        (number(0x3FD7_B957_AC40_0000), number(0x3DD1_AAC4_5763_6FD4)),
        (number(0x3FD8_47BC_33C0_0000), number(0x3DD8_618D_C7C0_94EF)),
        (number(0x3FD8_D546_73C0_0000), number(0xBDC4_791C_A985_EDB5)),
        (number(0x3FD9_61F9_0540_0000), number(0xBDD8_BF64_730A_6285)),
        (number(0x3FD9_EDD6_7580_0000), number(0x3DDB_25DF_88DB_1CFA)),
        (number(0x3FDA_78E1_4700_0000), number(0xBDC0_8217_5AFB_F4AD)),
        (number(0x3FDB_031B_F000_0000), number(0xBDDF_9BCB_999F_E93D)),
        (number(0x3FDB_8C88_DC00_0000), number(0xBDBD_E619_A328_8A7D)),
        (number(0x3FDC_152A_6C40_0000), number(0xBDDB_351A_3FDA_35B5)),
        (number(0x3FDC_9D02_F6C0_0000), number(0x3DC4_8F67_A6FF_8F47)),
        (number(0x3FDD_2414_C800_0000), number(0x3DC7_E4FA_A42B_7DA9)),
        (number(0x3FDD_AA62_2200_0000), number(0x3DB9_3EE4_049D_295C)),
        (number(0x3FDE_2FED_3D00_0000), number(0x3DC2_E530_1BE4_4AAE)),
        (number(0x3FDE_B4B8_47C0_0000), number(0x3DD1_5BCE_53E5_C9E6)),
        (number(0x3FDF_38C5_67C0_0000), number(0xBDA9_D5F9_780E_4169)),
        (number(0x3FDF_BC16_B900_0000), number(0x3DA3_4051_1D46_CCC5)),
        (number(0x3FE0_1F57_2780_0000), number(0xBDDB_3640_1B9A_8108)),
        (number(0x3FE0_6047_1A00_0000), number(0xBDDB_629B_82CD_C1C2)),
        (number(0x3FE0_A0DC_3500_0000), number(0xBDCC_7810_FFC9_CA4D)),
        (number(0x3FE0_E117_7540_0000), number(0x3DDA_F822_275D_5794)),
        (number(0x3FE1_20F9_D3A0_0000), number(0xBDAE_7F8D_2B52_E9FC)),
        (number(0x3FE1_6084_44A0_0000), number(0xBDD4_3FF3_F0EA_6438)),
        (number(0x3FE1_9FB7_B900_0000), number(0xBDD9_B7BD_1D3C_7956)),
        (number(0x3FE1_DE95_1DA0_0000), number(0xBDBA_22CF_3C2D_9BCA)),
        (number(0x3FE2_1D1D_5BC0_0000), number(0xBDD2_54CB_9D5E_17A6)),
        (number(0x3FE2_5B51_58C0_0000), number(0xBDD1_85F7_52F2_E5FE)),
        (number(0x3FE2_9931_F680_0000), number(0xBDCB_AA7E_B830_988C)),
        (number(0x3FE2_D6C0_1360_0000), number(0xBDDF_D8FF_36AD_63AF)),
        (number(0x3FE3_13FC_8A20_0000), number(0xBDC3_2437_1837_16FC)),
        (number(0x3FE3_50E8_3260_0000), number(0xBDD1_F04E_2F26_6CD8)),
        (number(0x3FE3_8D83_E020_0000), number(0x3DDE_BA12_5037_C386)),
        (number(0x3FE3_C9D0_64A0_0000), number(0xBDDE_A3DB_BA67_D49B)),
        (number(0x3FE4_05CE_8D40_0000), number(0xBDCC_2D10_504B_4139)),
        (number(0x3FE4_417F_24C0_0000), number(0x3DD0_42C9_5B63_5B95)),
        (number(0x3FE4_7CE2_F2E0_0000), number(0xBDDF_B4F2_3978_DE2E)),
        (number(0x3FE4_B7FA_BBE0_0000), number(0x3DC2_5E55_F161_9436)),
        (number(0x3FE4_F2C7_41A0_0000), number(0x3DD3_E67C_EEA0_FE17)),
        (number(0x3FE5_2D49_42E0_0000), number(0x3DC1_E425_3BD2_6E12)),
        (number(0x3FE5_6781_7B80_0000), number(0x3DCA_C0B1_EC5E_9AFF)),
        (number(0x3FE5_A170_A4C0_0000), number(0xBD8C_A8F5_0E5F_4361)),
        (number(0x3FE5_DB17_7500_0000), number(0x3DD0_8278_9384_8F57)),
        (number(0x3FE6_1476_A040_0000), number(0xBDDC_9DEE_CC62_3723)),
        (number(0x3FE6_4D8E_D780_0000), number(0xBDDC_C820_CF08_1DFF)),
        (number(0x3FE6_8660_C960_0000), number(0x3DDE_DF0E_6F17_703B)),
        (number(0x3FE6_BEED_2260_0000), number(0xBDDE_64A3_E8EA_B0BF)),
        (number(0x3FE6_F734_8BC0_0000), number(0x3DC7_185E_9A1F_C3CD)),
        (number(0x3FE7_2F37_AD20_0000), number(0xBDD6_74A0_68C5_D323)),
        (number(0x3FE7_66F7_2B20_0000), number(0x3DC8_F7B7_378A_D99D)),
        (number(0x3FE7_9E73_A8A0_0000), number(0xBDDF_F3C0_7666_D849)),
        (number(0x3FE7_D5AD_C5A0_0000), number(0x3D8E_2910_108E_ECA7)),
        (number(0x3FE8_0CA6_2060_0000), number(0x3DD2_9BF1_9223_4498)),
        (number(0x3FE8_435D_54C0_0000), number(0x3DD4_6EE7_6F9C_EC18)),
        (number(0x3FE8_79D3_FC80_0000), number(0xBDC3_123D_066F_DD7C)),
        (number(0x3FE8_B00A_AF20_0000), number(0xBDD2_56AE_3D26_E48E)),
        (number(0x3FE8_E602_0220_0000), number(0x3DBE_B304_3F56_0181)),
        (number(0x3FE9_1BBA_8920_0000), number(0xBD9D_1EE9_69A9_5F53)),
        (number(0x3FE9_5134_D580_0000), number(0x3DC3_8B8D_9D31_E6ED)),
        (number(0x3FE9_8671_76E0_0000), number(0xBDC7_1F45_EACA_6BEC)),
        (number(0x3FE9_BB70_FAC0_0000), number(0xBDD4_6366_F7A6_C66F)),
        (number(0x3FE9_F033_ECC0_0000), number(0x3DD1_D2AC_A399_A1C1)),
        (number(0x3FEA_24BA_D6E0_0000), number(0x3DCF_EDDA_AB98_204A)),
        (number(0x3FEA_5906_4120_0000), number(0xBDD9_D537_B433_0351)),
        (number(0x3FEA_8D16_B180_0000), number(0xBDAD_8BB4_D473_5A08)),
        (number(0x3FEA_C0EC_ACA0_0000), number(0xBDCB_B313_5F0B_0C5D)),
        (number(0x3FEA_F488_B520_0000), number(0xBDD0_DA54_A914_E2D2)),
        (number(0x3FEB_27EB_4C00_0000), number(0xBDCC_3DD6_E4A5_3727)),
        (number(0x3FEB_5B14_F080_0000), number(0x3DDF_2CCB_CD0D_3CC0)),
        (number(0x3FEB_8E06_2080_0000), number(0x3DD0_E612_3A74_764B)),
        (number(0x3FEB_C0BF_5800_0000), number(0xBDDB_93F4_DC55_9292)),
        (number(0x3FEB_F341_1140_0000), number(0x3DC1_929A_F37D_1EDF)),
        (number(0x3FEC_258B_C560_0000), number(0x3DC9_20A2_ADF6_FA04)),
        (number(0x3FEC_579F_EBC0_0000), number(0xBDD4_9350_5DAC_D2ED)),
        (number(0x3FEC_897D_FA00_0000), number(0x3DDB_6B1B_0E66_C4BA)),
        (number(0x3FEC_BB26_64C0_0000), number(0x3DD9_F9EB_5D9A_F609)),
        (number(0x3FEC_EC99_9EE0_0000), number(0xBDBD_6FE8_14EA_4482)),
        (number(0x3FED_1DD8_19C0_0000), number(0xBDD6_781E_6DB1_BA13)),
        (number(0x3FED_4EE2_4560_0000), number(0x3DC7_18AA_CB6E_C755)),
        (number(0x3FED_7FB8_90A0_0000), number(0xBDC3_564E_E1BF_5FFA)),
        (number(0x3FED_B05B_68A0_0000), number(0x3DB7_DB25_3DFF_5E05)),
        (number(0x3FED_E0CB_3980_0000), number(0xBDD9_8EB7_32F5_844E)),
        (number(0x3FEE_1108_6DA0_0000), number(0x3DDE_E92C_53D9_19B5)),
        (number(0x3FEE_4113_6EA0_0000), number(0x3DDC_AA7A_35C9_F767)),
        (number(0x3FEE_70EC_A480_0000), number(0xBDA0_7911_9D40_8333)),
        (number(0x3FEE_A094_75E0_0000), number(0x3DDC_7873_DC73_ABA1)),
        (number(0x3FEE_D00B_4880_0000), number(0x3DD7_D846_AE1F_8EAE)),
        (number(0x3FEE_FF51_80A0_0000), number(0x3DDF_A7C7_8C9E_6769)),
        (number(0x3FEF_2E67_8180_0000), number(0xBDA4_7BAF_53DD_1263)),
        (number(0x3FEF_5D4D_ACE0_0000), number(0x3DDE_6D7C_BA1B_BE66)),
        (number(0x3FEF_8C04_63C0_0000), number(0x3DDD_18D1_1CA3_6FD3)),
        (number(0x3FEF_BA8C_05C0_0000), number(0x3DC5_137C_FEBA_9FF9)),
        (number(0x3FEF_E8E4_F160_0000), number(0xBDC0_B97F_6898_76EF)),
    ],
    two: [number(0x3FF0_0000_0000_0000), number(0x0000_0000_0000_0000)],
    factor: (number(0x3FF7_1547_652B_82FE), number(0x3C77_77D0_FFDA_0D20)),
    natural: false,
};

/// The logarithm to base 10: computed by [`DECIMAL_DERIVED`], as [`NATURAL`] and times 1 / ln 10. Equal to it in every
/// bit, by the check of this module.
pub(super) const DECIMAL: LogBase = LogBase {
    table: [
        (number(0x3F5B_BD9E_8000_0000), number(0x3DD4_82AF_08AC_8824)),
        (number(0x3F74_B995_6000_0000), number(0x3DCE_950D_E87E_D257)),
        (number(0x3F81_344D_A800_0000), number(0x3DD1_6BAA_94D8_F960)),
        (number(0x3F87_FE71_D000_0000), number(0xBDD9_D8CA_7CE5_6BBC)),
        (number(0x3F8E_BB6A_F800_0000), number(0xBDCA_C1D1_1C95_08CA)),
        (number(0x3F92_B5B5_EC00_0000), number(0x3D60_4E98_ADE6_B69A)),
        (number(0x3F96_0753_0000_0000), number(0x3DAD_4A77_ADD4_4902)),
        (number(0x3F99_52A4_F400_0000), number(0xBDDD_3A51_71F2_127A)),
        (number(0x3F9C_97C3_7400_0000), number(0xBDC4_307E_B824_6901)),
        (number(0x3F9F_D6C5_B000_0000), number(0x3DC0_A389_70C0_02C8)),
        (number(0x3FA1_87E1_2A00_0000), number(0x3DD5_B00E_ECD6_E0E4)),
        (number(0x3FA3_2167_C800_0000), number(0x3DB5_EE6C_CDA8_DB5C)),
        (number(0x3FA4_B801_8C00_0000), number(0xBDDB_C256_15E4_3522)),
        (number(0x3FA6_4BB9_1200_0000), number(0x3DDA_CB80_E3DF_F3BE)),
        (number(0x3FA7_DC98_C600_0000), number(0xBDDC_6FB7_B629_AA66)),
        (number(0x3FA9_6AAA_D000_0000), number(0xBDA0_30C4_4723_0C27)),
        (number(0x3FAA_F5F9_2C00_0000), number(0xBDDF_E33E_0B24_3EB2)),
        (number(0x3FAC_7E8D_9A00_0000), number(0xBDD9_5EC0_E839_DB43)),
        (number(0x3FAE_0471_AA00_0000), number(0x3DA8_68F4_8ACA_6F3A)),
        (number(0x3FAF_87AE_BC00_0000), number(0xBDD7_863F_4450_DBE5)),
        (number(0x3FB0_8426_FD00_0000), number(0xBDC2_708C_8E66_24F6)),
        (number(0x3FB1_432C_3200_0000), number(0xBDDB_A0BE_088A_6AEE)),
        (number(0x3FB2_00EB_6400_0000), number(0xBDD9_73A3_5C2F_24FC)),
        (number(0x3FB2_BD68_E400_0000), number(0x3DD8_84DC_59F5_FA97)),
        (number(0x3FB3_78A8_F000_0000), number(0xBDDE_DA38_79DE_E0ED)),
        (number(0x3FB4_32AF_AB00_0000), number(0x3DD7_74FF_AE69_F342)),
        (number(0x3FB4_EB81_2A00_0000), number(0xBDDA_0C87_165E_8D56)),
        (number(0x3FB5_A321_6800_0000), number(0xBDD3_343F_739A_791C)),
        (number(0x3FB6_5994_5000_0000), number(0xBDDD_17F4_D9D9_C8EB)),
        (number(0x3FB7_0EDD_B800_0000), number(0xBDC4_0AFC_4E82_4FFF)),
        (number(0x3FB7_C301_6500_0000), number(0xBDD6_7DF2_7DDF_36BC)),
        (number(0x3FB8_7603_0800_0000), number(0xBDC6_552A_8B33_4027)),
        (number(0x3FB9_27E6_4200_0000), number(0xBDDF_C21C_069B_6325)),
        (number(0x3FB9_D8AE_A100_0000), number(0xBDDE_D559_0525_172B)),
        (number(0x3FBA_885F_A300_0000), number(0xBDC4_F571_3BA6_CC31)),
        (number(0x3FBB_36FC_B600_0000), number(0xBD9D_05D9_AA2A_EAA8)),
        (number(0x3FBB_E489_3700_0000), number(0x3DD8_B2FD_A683_FA37)),
        (number(0x3FBC_9108_7500_0000), number(0xBDBF_6067_947B_7EE5)),
        (number(0x3FBD_3C7D_AD00_0000), number(0xBDA5_0FEA_68A6_E259)),
        (number(0x3FBD_E6EC_0F00_0000), number(0x3DCC_9582_5C81_9549)),
        (number(0x3FBE_9056_BD00_0000), number(0xBDD3_3A86_13CB_B5A7)),
        (number(0x3FBF_38C0_C800_0000), number(0x3DC9_2EC2_D6B2_CD91)),
        (number(0x3FBF_E02D_3700_0000), number(0xBDD7_1AA4_A708_629C)),
        (number(0x3FC0_434F_7F80_0000), number(0x3DD8_F983_5FFF_5AA1)),
        (number(0x3FC0_960C_8680_0000), number(0xBDDB_8DFC_D3B9_5E6D)),
        (number(0x3FC0_E84F_1D80_0000), number(0x3DD6_DA93_2AE9_ABCA)),
        (number(0x3FC1_3A18_AE00_0000), number(0x3DD2_B5CC_4E86_BB69)),
        (number(0x3FC1_8B6A_9A00_0000), number(0xBDDC_04C3_9D66_79F7)),
        (number(0x3FC1_DC46_3C80_0000), number(0x3DD2_0EFC_2368_2E16)),
        (number(0x3FC2_2CAC_ED00_0000), number(0xBDCD_9153_7EE4_22C3)),
        (number(0x3FC2_7C9F_FB00_0000), number(0xBDC8_D63E_EC79_2988)),
        (number(0x3FC2_CC20_B180_0000), number(0xBDB9_7B0D_4EEF_3564)),
        (number(0x3FC3_1B30_5600_0000), number(0xBDDD_C773_FF25_EFA3)),
        (number(0x3FC3_69D0_2780_0000), number(0x3DDA_3179_DE5A_5412)),
        (number(0x3FC3_B801_6200_0000), number(0xBDD4_7866_6532_C1AB)),
        (number(0x3FC4_05C5_3980_0000), number(0x3DC8_3761_90C4_8F1F)),
        (number(0x3FC4_531C_DF80_0000), number(0xBDD3_F29C_CA38_A6FC)),
        (number(0x3FC4_A009_7E80_0000), number(0x3DAD_8CA5_BD0D_C622)),
        (number(0x3FC4_EC8C_3E00_0000), number(0xBDDE_D74B_4FFD_585E)),
        (number(0x3FC5_38A6_3F00_0000), number(0xBDC4_CFEE_D204_B32F)),
        (number(0x3FC5_8458_9F80_0000), number(0xBDDD_F712_9BCD_0790)),
        (number(0x3FC5_CFA4_7780_0000), number(0x3DAF_875C_A20F_9ACF)),
        (number(0x3FC6_1A8A_DC00_0000), number(0x3D96_55E8_F963_8ACA)),
        (number(0x3FC6_650C_DC80_0000), number(0x3DD4_FD56_6395_8265)),
        (number(0x3FC6_AF2B_8500_0000), number(0x3DD9_6441_FE4C_3E8D)),
        (number(0x3FC6_F8E7_DD00_0000), number(0x3DD4_9FD8_627C_958E)),
        (number(0x3FC7_4242_E800_0000), number(0x3DA8_5D04_51AF_B4A9)),
        (number(0x3FC7_8B3D_A580_0000), number(0xBDDD_F39E_22B4_CB32)),
        (number(0x3FC7_D3D9_1080_0000), number(0xBDB6_0937_2F78_3988)),
        (number(0x3FC8_1C16_2180_0000), number(0xBDD5_243D_B3FA_96F2)),
        (number(0x3FC8_63F5_CC00_0000), number(0xBDCD_A913_6305_79B0)),
        (number(0x3FC8_AB79_0080_0000), number(0xBDC6_BA74_E07A_DA79)),
        (number(0x3FC8_F2A0_AB80_0000), number(0x3DCE_2695_D0BB_4474)),
        (number(0x3FC9_396D_B680_0000), number(0x3DD6_18DE_02C4_35E7)),
        (number(0x3FC9_7FE1_0780_0000), number(0xBDDB_F202_6895_6D76)),
        (number(0x3FC9_C5FB_8000_0000), number(0xBDDF_383D_2787_75BF)),
        (number(0x3FCA_0BBD_FF00_0000), number(0x3DC4_360E_65DB_D51D)),
        (number(0x3FCA_5129_6100_0000), number(0xBDAE_9D47_CBBA_746E)),
        (number(0x3FCA_963E_7E00_0000), number(0xBDB9_CF07_F992_7AEE)),
        (number(0x3FCA_DAFE_2B80_0000), number(0xBDC9_BD27_3827_BF12)),
        (number(0x3FCB_1F69_3B80_0000), number(0x3DCF_C44F_0B69_8F90)),
        (number(0x3FCB_6380_7E00_0000), number(0xBDC7_4328_CF7F_04C5)),
        (number(0x3FCB_A744_BE80_0000), number(0x3DC4_3831_4E04_7DD8)),
        (number(0x3FCB_EAB6_C700_0000), number(0x3DBB_19E5_94BE_D301)),
        (number(0x3FCC_2DD7_5E00_0000), number(0xBDC9_9B31_6FFB_8CB9)),
        (number(0x3FCC_70A7_4700_0000), number(0xBDCB_8F76_67E5_4786)),
        (number(0x3FCC_B327_4300_0000), number(0x3DBD_93F2_209B_B256)),
        (number(0x3FCC_F558_1080_0000), number(0x3DDD_8329_D5E6_578C)),
        (number(0x3FCD_373A_6B80_0000), number(0x3DC9_FB0C_B56F_B79F)),
        (number(0x3FCD_78CF_0D00_0000), number(0xBDDD_E451_66FB_FB0F)),
        (number(0x3FCD_BA16_AB00_0000), number(0xBDDC_E5B9_1CB5_A3AA)),
        (number(0x3FCD_FB11_F980_0000), number(0x3DD6_1F81_8FC0_25C2)),
        (number(0x3FCE_3BC1_AB00_0000), number(0x3DBC_33FC_7AAC_54A8)),
        (number(0x3FCE_7C26_6E00_0000), number(0x3DCA_5FF2_4A2A_10D7)),
        (number(0x3FCE_BC40_EF80_0000), number(0x3DD0_D0A1_3586_D8FE)),
        (number(0x3FCE_FC11_DA00_0000), number(0x3DD0_A195_AE46_779F)),
        (number(0x3FCF_3B99_D600_0000), number(0xBDD8_EFB8_BAAD_9C69)),
        (number(0x3FCF_7AD9_8880_0000), number(0x3DCE_EE46_B6A9_7F22)),
        (number(0x3FCF_B9D1_9680_0000), number(0xBDD4_CDAF_7284_55FA)),
        (number(0x3FCF_F882_A080_0000), number(0x3DBA_5F12_A063_5C43)),
        (number(0x3FD0_1B76_A340_0000), number(0x3DDD_D374_FEC8_EBD0)),
        (number(0x3FD0_3A89_1340_0000), number(0xBDDE_57A3_B790_DA3B)),
        (number(0x3FD0_5978_ED40_0000), number(0xBDAF_47A4_A4C2_9045)),
        (number(0x3FD0_7846_7E40_0000), number(0x3DD4_EA75_26E6_90F9)),
        (number(0x3FD0_96F2_1200_0000), number(0x3DD6_2B9F_3795_4268)),
        (number(0x3FD0_B57B_F340_0000), number(0xBDCF_0643_1576_2DFD)),
        (number(0x3FD0_D3E4_6B40_0000), number(0x3DDF_5D3E_742D_07CE)),
        (number(0x3FD0_F22B_C380_0000), number(0xBDD2_AB4F_940B_6A92)),
        (number(0x3FD1_1052_4340_0000), number(0xBDBF_D99D_DFD8_0F97)),
        (number(0x3FD1_2E58_31C0_0000), number(0xBDC7_7F67_63FD_3DAA)),
        (number(0x3FD1_4C3D_D500_0000), number(0xBDCC_75DF_1365_1965)),
        (number(0x3FD1_6A03_7200_0000), number(0x3DDF_4120_683B_8863)),
        (number(0x3FD1_87A9_4D80_0000), number(0x3DCB_F68B_048A_458A)),
        (number(0x3FD1_A52F_AAC0_0000), number(0xBDC4_F6FF_1B9A_4287)),
        (number(0x3FD1_C296_CC40_0000), number(0xBDC1_5D79_C81D_9F63)),
        (number(0x3FD1_DFDE_F400_0000), number(0xBDDD_C04A_16E2_7170)),
        (number(0x3FD1_FD08_62C0_0000), number(0xBDC3_E900_55E2_669A)),
        (number(0x3FD2_1A13_5900_0000), number(0xBDD9_507A_DFB2_3064)),
        (number(0x3FD2_3700_15C0_0000), number(0x3DDF_B60D_4A08_982C)),
        (number(0x3FD2_53CE_D840_0000), number(0x3DBD_DEF6_F3DF_E459)),
        (number(0x3FD2_707F_DE00_0000), number(0x3DA2_4E9C_33D1_5E3E)),
        (number(0x3FD2_8D13_6440_0000), number(0xBDC4_C7F9_1D54_22D3)),
        (number(0x3FD2_A989_A740_0000), number(0x3DC6_0CC9_F191_8AF4)),
        (number(0x3FD2_C5E2_E300_0000), number(0xBDC9_706C_8962_E093)),
        (number(0x3FD2_E21F_5240_0000), number(0xBDD6_CB1F_A1DE_F9D7)),
        (number(0x3FD2_FE3F_2F40_0000), number(0xBDC6_CF01_9C18_F5CE)),
        (number(0x3FD3_1A42_B3C0_0000), number(0xBDD2_FA8F_A1DC_6DB8)),
        (number(0x3FD3_362A_1880_0000), number(0xBDAB_2F48_FA34_2410)),
    ],
    two: [number(0x3FD3_4413_5080_0000), number(0x3DDF_79FE_F311_F12B)],
    factor: (number(0x3FDB_CB7B_1526_E50E), number(0x3C69_5355_BAAA_FAD0)),
    natural: false,
};

/// The coefficients of the logarithm after the reduction by the table: computed by [`LOGARITHM_DERIVED`], the Taylor
/// series of ln(1 + z), one division each. Equal to it in every bit, by the check of this module.
pub(super) const LOGARITHM: [f64; 5] = [
    number(0x3FD5_5555_5555_5555),
    number(0xBFD0_0000_0000_0000),
    number(0x3FC9_9999_9999_999A),
    number(0xBFC5_5555_5555_5555),
    number(0x3FC2_4924_9249_2492),
];

/// The coefficients of the logarithm near 1: computed by [`LOGARITHM_NEAR_ONE_DERIVED`], the Taylor series of ln(1 + f)
/// economized over the interval near 1. Equal to it in every bit, by the check of this module.
pub(super) const LOGARITHM_NEAR_ONE: [f64; 8] = [
    number(0x3FD5_5555_5555_5549),
    number(0xBFCF_FFFF_FFFF_FFA0),
    number(0x3FC9_9999_99A5_41B6),
    number(0xBFC5_5555_5569_5F2B),
    number(0x3FC2_4923_A932_8BBA),
    number(0xBFBF_FFFD_BF04_41C2),
    number(0x3FBC_7D6D_7C3E_3DAA),
    number(0xBFB9_A59D_886E_C0DD),
];

/// The expansions of the arctangent at j/16, j = 0 … 16: computed by [`ATAN_TAYLOR_DERIVED`], the values from the
/// series of the arctangent in integers of many words, the rest of each expansion economized over the interval of its
/// node. Equal to it in every bit, by the check of this module.
pub(super) const ATAN_TAYLOR: [Taylor; ATAN_NODES + 1] = [
    Taylor {
        value: (number(0x0000_0000_0000_0000), number(0x0000_0000_0000_0000)),
        slope: (number(0x3FF0_0000_0000_0000), number(0x0000_0000_0000_0000)),
        higher: [
            number(0x0000_0000_0000_0000),
            number(0xBFD5_5555_5555_5521),
            number(0x0000_0000_0000_0000),
            number(0x3FC9_9999_9983_D2B9),
            number(0x0000_0000_0000_0000),
            number(0xBFC2_4923_58A1_FB65),
            number(0x0000_0000_0000_0000),
            number(0x3FBC_64B4_11B4_03FA),
        ],
    },
    Taylor {
        value: (number(0x3FAF_F55B_B72C_FDE9), number(0x3C58_DB2C_9E4B_7038)),
        slope: (number(0x3FEF_E01F_E01F_E020), number(0xBC6F_E01F_E01F_E020)),
        higher: [
            number(0xBFAF_C05F_809F_40A4),
            number(0xBFD4_D693_03BA_8764),
            number(0x3FAF_61BC_46B7_67E5),
            number(0x3FC8_2084_CAA5_B7C2),
            number(0xBFAE_DA82_B4D0_EBBD),
            number(0xBFC0_57E2_7917_B173),
            number(0x3FAE_1D83_D11A_D486),
            number(0x3FB7_9D98_E711_7149),
        ],
    },
    Taylor {
        value: (number(0x3FBF_D5BA_9AAC_2F6D), number(0x3C68_CB22_5E62_7CFA)),
        slope: (number(0x3FEF_81F8_1F81_F820), number(0xBC8F_81F8_1F81_F820)),
        higher: [
            number(0xBFBF_05E0_9D0D_C0EF),
            number(0xBFD3_68C3_AA76_E1CD),
            number(0x3FBD_9B16_B37B_5E35),
            number(0x3FC4_0489_9444_8299),
            number(0xBFBB_A55B_E98F_A5DB),
            number(0xBFB6_52E4_70C2_DE82),
            number(0x3FB9_2E0F_38CE_90A8),
            number(0x3FA7_227A_FD65_CB1D),
        ],
    },
    Taylor {
        value: (number(0x3FC7_B97B_4BCE_5B02), number(0x3C53_47B0_B4F8_81C8)),
        slope: (number(0x3FEE_E9C7_F845_8E02), number(0xBC61_6380_7BA7_1FE1)),
        higher: [
            number(0xBFC6_65C2_26D6_9ED7),
            number(0xBFD1_344B_B737_E906),
            number(0x3FC4_2ACA_8B88_4733),
            number(0x3FBC_32D8_F693_D2DC),
            number(0xBFC1_3E9A_0398_6238),
            number(0xBFA1_7F40_A6ED_D800),
            number(0x3FBB_B899_1C1A_E38A),
            number(0xBF82_C706_B173_CFCC),
        ],
    },
    Taylor {
        value: (number(0x3FCF_5B75_F92C_80DD), number(0x3C68_AB6E_3CF7_AFBC)),
        slope: (number(0x3FEE_1E1E_1E1E_1E1E), number(0x3C6E_1E1E_1E1E_1E1E)),
        higher: [
            number(0xBFCC_5894_D10D_497A),
            number(0xBFCC_E6DE_0253_D2C1),
            number(0x3FC7_8A3A_08D2_840A),
            number(0x3FAD_D5F2_6A9A_7236),
            number(0xBFC1_B1FA_744A_A892),
            number(0x3F90_FC37_CAA5_4A2F),
            number(0x3FB7_359F_EAA4_24AE),
            number(0xBFA9_966E_FF2C_BBB2),
        ],
    },
    Taylor {
        value: (number(0x3FD3_6277_3707_EBCB), number(0x3C89_A716_AED2_6349)),
        slope: (number(0x3FED_272C_A3FC_5B1A), number(0x3C8A_E01D_272C_A3FC)),
        higher: [
            number(0xBFD0_997E_8AEC_9D8C),
            number(0xBFC6_CF66_66D5_C13D),
            number(0x3FC8_DD1E_8F25_2ED1),
            number(0x3F82_483B_3463_7F2A),
            number(0xBFBF_495D_06A9_1D22),
            number(0x3FAB_9093_24E4_94DC),
            number(0x3FAD_03A0_DBA5_43DD),
            number(0xBFB1_1483_8011_AE9D),
        ],
    },
    Taylor {
        value: (number(0x3FD6_F619_41E4_DEF0), number(0x3C81_CE2A_8C84_8B73)),
        slope: (number(0x3FEC_0E07_0381_C0E0), number(0x3C8C_0E07_0381_C0E0)),
        higher: [
            number(0xBFD2_726D_D135_C177),
            number(0xBFC0_9F37_B38C_C8F2),
            number(0x3FC8_5EAC_D7DD_1B2C),
            number(0xBFA0_4D69_80DF_7221),
            number(0xBFB8_054C_900B_18BA),
            number(0x3FB2_A47D_34F3_7ADA),
            number(0x3F94_51A4_51AB_44E9),
            number(0xBFAF_5094_CD9F_EA23),
        ],
    },
    Taylor {
        value: (number(0x3FDA_64EE_C3CC_23FC), number(0x3C86_D909_F257_A400)),
        slope: (number(0x3FEA_DBE8_7F94_905E), number(0x3C2A_DBE8_7F94_905E)),
        higher: [
            number(0xBFD3_B9D8_EAB5_4AFC),
            number(0xBFB5_7C09_645A_7FAE),
            number(0x3FC6_7953_180D_A69D),
            number(0xBFAF_2D8B_FF08_C3F0),
            number(0xBFAF_3882_C91D_BBAD),
            number(0x3FB3_2C44_9F35_9C51),
            number(0xBF83_D07D_B096_03B1),
            number(0xBFA5_C510_804F_8404),
        ],
    },
    Taylor {
        value: (number(0x3FDD_AC67_0561_BB4F), number(0x3C7A_2B7F_222F_65E0)),
        slope: (number(0x3FE9_9999_9999_999A), number(0xBC89_9999_9999_999A)),
        higher: [
            number(0xBFD4_7AE1_47AE_147F),
            number(0xBFA5_D867_C3EC_E279),
            number(0x3FC3_A92A_3059_6010),
            number(0xBFB3_EC46_0EDC_DB2F),
            number(0xBF9E_C21D_EDEB_416F),
            number(0x3FB0_A84A_3E8D_D157),
            number(0xBF9C_1ED3_8727_845B),
            number(0xBF95_7013_229D_D166),
        ],
    },
    Taylor {
        value: (number(0x3FE0_657E_94DB_30CF), number(0x3C98_A92D_A827_2D86)),
        slope: (number(0x3FE8_4F00_C278_0614), number(0xBC7F_E7B0_FF3D_87FA)),
        higher: [
            number(0xBFD4_C62C_B562_C627),
            number(0xBF7E_6495_B3A4_BA98),
            number(0x3FC0_63C2_F78F_0552),
            number(0xBFB5_8B78_45A6_5E3C),
            number(0xBF74_1C8A_7E74_53D5),
            number(0x3FA9_38D7_7113_783D),
            number(0xBFA1_67AA_31D7_E371),
            number(0xBF6A_E4B7_88C2_F474),
        ],
    },
    Taylor {
        value: (number(0x3FE1_E00B_ABDE_FEB3), number(0x3C9E_6D72_0D78_5997)),
        slope: (number(0x3FE7_02E0_5C0B_8170), number(0x3C77_02E0_5C0B_8170)),
        higher: [
            number(0xBFD4_AF2B_7821_5A78),
            number(0x3F95_D0B7_E9E4_AA5B),
            number(0x3FBA_1247_CA65_C301),
            number(0xBFB5_19E1_100A_905F),
            number(0x3F8A_7590_3854_BDB1),
            number(0x3FA0_9495_9872_605E),
            number(0xBFA0_9890_1BD3_51F6),
            number(0x3F7F_D746_F01D_A416),
        ],
    },
    Taylor {
        value: (number(0x3FE3_45F0_1CCE_37BB), number(0x3C81_0211_37C7_1102)),
        slope: (number(0x3FE5_BABC_C647_FA91), number(0x3C84_339B_8056_EAF3)),
        higher: [
            number(0xBFD4_49DB_0942_86CF),
            number(0x3FA6_55CA_AC4C_F130),
            number(0x3FB3_BBBD_2934_D208),
            number(0xBFB3_4A2F_963B_93CE),
            number(0x3F98_4D71_55E6_3132),
            number(0x3F91_F9AE_1679_C5E0),
            number(0xBF9B_0E08_5EDC_087C),
            number(0x3F89_E326_D0AC_4E82),
        ],
    },
    Taylor {
        value: (number(0x3FE4_978F_A326_9EE1), number(0x3C72_419A_87F2_A454)),
        slope: (number(0x3FE4_7AE1_47AE_147B), number(0xBC6E_B851_EB85_1EB8)),
        higher: [
            number(0xBFD3_A92A_3055_3261),
            number(0x3FAE_C21B_514D_88F0),
            number(0x3FAC_2F8B_88DE_E4B9),
            number(0xBFB0_BA99_08C9_B997),
            number(0x3F9D_7B0C_5E85_AD8A),
            number(0x3F79_5395_9285_FDFF),
            number(0xBF93_78F6_102A_582D),
            number(0x3F8A_E643_8BC3_DF68),
        ],
    },
    Taylor {
        value: (number(0x3FE5_D589_8716_9B18), number(0x3C60_028E_4BC5_E7C8)),
        slope: (number(0x3FE3_4679_ACE0_1346), number(0x3C8E_6B38_04D1_9E6B)),
        higher: [
            number(0xBFD2_DDFB_0391_3DA1),
            number(0x3FB2_4913_07B4_6908),
            number(0x3FA2_9C7E_4B94_A21C),
            number(0xBFAB_CA78_1F08_F623),
            number(0x3F9E_63CF_1811_C31B),
            number(0xBF59_5296_C310_1AB9),
            number(0xBF88_C36F_47B5_5EA0),
            number(0x3F87_0186_450E_6732),
        ],
    },
    Taylor {
        value: (number(0x3FE7_00A7_C578_4633), number(0x3C99_CF2C_B695_4842)),
        slope: (number(0x3FE2_1FB7_8121_FB78), number(0x3C62_1FB7_8121_FB78)),
        higher: [
            number(0xBFD1_F6A8_499E_4888),
            number(0x3FB4_1B15_E5DE_CB17),
            number(0x3F95_9BC9_409E_C435),
            number(0xBFA6_3B54_400D_0998),
            number(0x3F9C_90E8_B53D_A641),
            number(0xBF79_1F78_82FB_E688),
            number(0xBF7A_C91E_15BD_1F02),
            number(0x3F81_5150_44D8_1107),
        ],
    },
    Taylor {
        value: (number(0x3FE8_19D0_B715_8A4C), number(0x3C99_0227_758B_11BA)),
        slope: (number(0x3FE1_07FB_BE01_1080), number(0xBC81_07FB_BE01_1080)),
        higher: [
            number(0xBFD0_FEEB_4089_4FCC),
            number(0x3FB5_0E5A_FB91_25F4),
            number(0x3F82_A7C2_8433_5A95),
            number(0xBFA1_2BD2_4B49_C685),
            number(0x3F99_3FE1_469E_4913),
            number(0xBF81_156E_1602_BEE3),
            number(0xBF65_06D1_1BDE_298A),
            number(0x3F77_7389_46DA_8AE5),
        ],
    },
    Taylor {
        value: (number(0x3FE9_21FB_5444_2D18), number(0x3C81_A626_3314_5C06)),
        slope: (number(0x3FE0_0000_0000_0000), number(0x0000_0000_0000_0000)),
        higher: [
            number(0xBFCF_FFFF_FFFF_FFFF),
            number(0x3FB5_5555_5555_5552),
            number(0xBD69_9999_9999_999A),
            number(0xBF99_9999_9996_E015),
            number(0x3F95_5555_9555_5555),
            number(0xBF82_4924_E0C3_DB2C),
            number(0xBED9_9999_9999_999A),
            number(0x3F6C_7851_B095_94FC),
        ],
    },
];

/// The numerator and the denominator of the rational function of the arcsine: computed by [`ASIN_RATIONAL_DERIVED`],
/// fitted to the series of the arcsine. Equal to it in every bit, by the check of this module.
pub(super) const ASIN_RATIONAL: ([f64; 6], [f64; 5]) = (
    [
        number(0x3FC5_5555_5555_5555),
        number(0xBFD4_CE0F_5B87_7D76),
        number(0x3FC9_AAA9_3325_F6FE),
        number(0xBFA4_622A_9D44_ECD3),
        number(0x3F49_A548_5FA9_FB53),
        number(0x3F01_EFD5_7686_EF7B),
    ],
    [
        number(0x3FF0_0000_0000_0000),
        number(0xC003_3425_1E3F_37BC),
        number(0x4000_1FB1_113F_BBDF),
        number(0xBFE5_ECB1_4B4F_0869),
        number(0x3FB3_95A5_EAC1_2D7F),
    ],
);

/// Per interval of [1, 2) of width 1/64 its middle and the reciprocal of the middle: computed by
/// [`CBRT_MIDDLES_DERIVED`], one division each. Equal to it in every bit, by the check of this module.
pub(super) const CBRT_MIDDLES: [(f64, f64); CBRT_TABLE_SIZE] = [
    (number(0x3FF0_2000_0000_0000), number(0x3FEF_C07F_01FC_07F0)),
    (number(0x3FF0_6000_0000_0000), number(0x3FEF_4465_9E4A_4271)),
    (number(0x3FF0_A000_0000_0000), number(0x3FEE_CC07_B301_ECC0)),
    (number(0x3FF0_E000_0000_0000), number(0x3FEE_573A_C901_E574)),
    (number(0x3FF1_2000_0000_0000), number(0x3FED_E5D6_E3F8_868A)),
    (number(0x3FF1_6000_0000_0000), number(0x3FED_77B6_54B8_2C34)),
    (number(0x3FF1_A000_0000_0000), number(0x3FED_0CB5_8F6E_C074)),
    (number(0x3FF1_E000_0000_0000), number(0x3FEC_A4B3_055E_E191)),
    (number(0x3FF2_2000_0000_0000), number(0x3FEC_3F8F_01C3_F8F0)),
    (number(0x3FF2_6000_0000_0000), number(0x3FEB_DD2B_8994_06F7)),
    (number(0x3FF2_A000_0000_0000), number(0x3FEB_7D6C_3DDA_338B)),
    (number(0x3FF2_E000_0000_0000), number(0x3FEB_2036_406C_80D9)),
    (number(0x3FF3_2000_0000_0000), number(0x3FEA_C570_1AC5_701B)),
    (number(0x3FF3_6000_0000_0000), number(0x3FEA_6D01_A6D0_1A6D)),
    (number(0x3FF3_A000_0000_0000), number(0x3FEA_16D3_F97A_4B02)),
    (number(0x3FF3_E000_0000_0000), number(0x3FE9_C2D1_4EE4_A102)),
    (number(0x3FF4_2000_0000_0000), number(0x3FE9_70E4_F80C_B872)),
    (number(0x3FF4_6000_0000_0000), number(0x3FE9_20FB_49D0_E229)),
    (number(0x3FF4_A000_0000_0000), number(0x3FE8_D301_8D30_18D3)),
    (number(0x3FF4_E000_0000_0000), number(0x3FE8_86E5_F0AB_B04A)),
    (number(0x3FF5_2000_0000_0000), number(0x3FE8_3C97_7AB2_BEDD)),
    (number(0x3FF5_6000_0000_0000), number(0x3FE7_F405_FD01_7F40)),
    (number(0x3FF5_A000_0000_0000), number(0x3FE7_AD22_08E0_ECC3)),
    (number(0x3FF5_E000_0000_0000), number(0x3FE7_67DC_E434_A9B1)),
    (number(0x3FF6_2000_0000_0000), number(0x3FE7_2428_7F46_DEBC)),
    (number(0x3FF6_6000_0000_0000), number(0x3FE6_E1F7_6B43_37C7)),
    (number(0x3FF6_A000_0000_0000), number(0x3FE6_A13C_D153_7290)),
    (number(0x3FF6_E000_0000_0000), number(0x3FE6_61EC_6A51_22F9)),
    (number(0x3FF7_2000_0000_0000), number(0x3FE6_23FA_7701_6240)),
    (number(0x3FF7_6000_0000_0000), number(0x3FE5_E75B_B8D0_15E7)),
    (number(0x3FF7_A000_0000_0000), number(0x3FE5_AC05_6B01_5AC0)),
    (number(0x3FF7_E000_0000_0000), number(0x3FE5_71ED_3C50_6B3A)),
    (number(0x3FF8_2000_0000_0000), number(0x3FE5_3909_48F4_0FEB)),
    (number(0x3FF8_6000_0000_0000), number(0x3FE5_0150_1501_5015)),
    (number(0x3FF8_A000_0000_0000), number(0x3FE4_CAB8_8725_AF6E)),
    (number(0x3FF8_E000_0000_0000), number(0x3FE4_9539_E3B2_D067)),
    (number(0x3FF9_2000_0000_0000), number(0x3FE4_60CB_C7F5_CF9A)),
    (number(0x3FF9_6000_0000_0000), number(0x3FE4_2D66_25D5_1F87)),
    (number(0x3FF9_A000_0000_0000), number(0x3FE3_FB01_3FB0_13FB)),
    (number(0x3FF9_E000_0000_0000), number(0x3FE3_C995_A47B_ABE7)),
    (number(0x3FFA_2000_0000_0000), number(0x3FE3_991C_2C18_7F63)),
    (number(0x3FFA_6000_0000_0000), number(0x3FE3_698D_F3DE_0748)),
    (number(0x3FFA_A000_0000_0000), number(0x3FE3_3AE4_5B57_BCB2)),
    (number(0x3FFA_E000_0000_0000), number(0x3FE3_0D19_0130_D190)),
    (number(0x3FFB_2000_0000_0000), number(0x3FE2_E025_C04B_8097)),
    (number(0x3FFB_6000_0000_0000), number(0x3FE2_B404_AD01_2B40)),
    (number(0x3FFB_A000_0000_0000), number(0x3FE2_88B0_1288_B013)),
    (number(0x3FFB_E000_0000_0000), number(0x3FE2_5E22_7080_92F1)),
    (number(0x3FFC_2000_0000_0000), number(0x3FE2_3456_789A_BCDF)),
    (number(0x3FFC_6000_0000_0000), number(0x3FE2_0B47_0C67_C0D9)),
    (number(0x3FFC_A000_0000_0000), number(0x3FE1_E2EF_3B3F_B874)),
    (number(0x3FFC_E000_0000_0000), number(0x3FE1_BB4A_4046_ED29)),
    (number(0x3FFD_2000_0000_0000), number(0x3FE1_9453_808C_A29C)),
    (number(0x3FFD_6000_0000_0000), number(0x3FE1_6E06_8942_7379)),
    (number(0x3FFD_A000_0000_0000), number(0x3FE1_485F_0E0A_CD3B)),
    (number(0x3FFD_E000_0000_0000), number(0x3FE1_2358_E75D_3033)),
    (number(0x3FFE_2000_0000_0000), number(0x3FE0_FEF0_10FE_F011)),
    (number(0x3FFE_6000_0000_0000), number(0x3FE0_DB20_A88F_4696)),
    (number(0x3FFE_A000_0000_0000), number(0x3FE0_B7E6_EC25_9DC8)),
    (number(0x3FFE_E000_0000_0000), number(0x3FE0_953F_3901_0954)),
    (number(0x3FFF_2000_0000_0000), number(0x3FE0_7326_0A47_F7C6)),
    (number(0x3FFF_6000_0000_0000), number(0x3FE0_5197_F7D7_3404)),
    (number(0x3FFF_A000_0000_0000), number(0x3FE0_3091_B51F_5E1A)),
    (number(0x3FFF_E000_0000_0000), number(0x3FE0_1010_1010_1010)),
];

/// The cube roots of 2^r times the middles of [`CBRT_MIDDLES`], r = 0, 1, 2, as double-doubles: computed by
/// [`CBRT_TABLE_DERIVED`], Newton's method and one step with the residual as a double-double. Equal to it in every bit,
/// by the check of this module.
pub(super) const CBRT_TABLE: [[(f64, f64); CBRT_TABLE_SIZE]; 3] = [
    [
        (number(0x3FF0_0AA3_9615_2144), number(0x3C9E_3A78_588C_AA13)),
        (number(0x3FF0_1FC0_D20E_677F), number(0xBC60_B9AF_3806_277E)),
        (number(0x3FF0_34A7_50DF_17AD), number(0x3C86_3BA6_93E8_409B)),
        (number(0x3FF0_4958_7001_C4B2), number(0x3C85_837B_473C_9CF9)),
        (number(0x3FF0_5DD5_7F33_930C), number(0x3C8E_0A22_B9F4_6242)),
        (number(0x3FF0_721F_C12F_9CBF), number(0x3C8B_9FF0_EBE7_7087)),
        (number(0x3FF0_8638_6C5D_CF0E), number(0x3C9F_66BC_0981_33F2)),
        (number(0x3FF0_9A20_AB76_428F), number(0x3C9C_182D_E2E7_9B69)),
        (number(0x3FF0_ADD9_9E19_F64D), number(0x3C90_C00F_5EE6_FD72)),
        (number(0x3FF0_C164_5961_C169), number(0xBC83_2328_6C7A_EEC5)),
        (number(0x3FF0_D4C1_E864_3B88), number(0xBC94_E86B_6CD8_5E8B)),
        (number(0x3FF0_E7F3_4CB3_4B42), number(0xBC8F_3CC4_FA73_BB59)),
        (number(0x3FF0_FAF9_7ED1_FA58), number(0xBC9D_8B7F_3727_5CEA)),
        (number(0x3FF1_0DD5_6EA3_219B), number(0xBC97_C9A7_334D_2FC3)),
        (number(0x3FF1_2088_03D1_71F4), number(0x3C9B_8A83_32BB_01E1)),
        (number(0x3FF1_3312_1E31_54AD), number(0xBC84_04FD_8C15_6BD9)),
        (number(0x3FF1_4574_961D_12E0), number(0xBC78_D855_502C_E6BE)),
        (number(0x3FF1_57B0_3CCB_AAD6), number(0xBC97_EAAE_FB88_51C5)),
        (number(0x3FF1_69C5_DCA2_B191), number(0x3C88_C5E8_81DD_CEF7)),
        (number(0x3FF1_7BB6_3983_9755), number(0xBC90_BC3C_6023_4153)),
        (number(0x3FF1_8D82_1114_9EF1), number(0xBC4E_53EC_D61F_4B1F)),
        (number(0x3FF1_9F2A_1B05_D172), number(0xBC9D_C895_4723_91D6)),
        (number(0x3FF1_B0AF_0952_3200), number(0xBC93_C804_AF76_A63B)),
        (number(0x3FF1_C211_887D_70A0), number(0xBC57_A6FF_078B_E803)),
        (number(0x3FF1_D352_3FCE_55AD), number(0x3C87_C0CC_D34C_7E73)),
        (number(0x3FF1_E471_D186_1B9C), number(0xBC9A_E97A_393D_D7D7)),
        (number(0x3FF1_F570_DB14_E896), number(0xBC9C_BBD5_09A5_4E0E)),
        (number(0x3FF2_064F_F54B_95E0), number(0xBC97_AA76_7BA6_4CB7)),
        (number(0x3FF2_170F_B48A_EF9C), number(0x3C72_21B7_B749_3ECD)),
        (number(0x3FF2_27B0_A8F0_9477), number(0x3C78_8FD1_104E_D211)),
        (number(0x3FF2_3833_5E81_99F6), number(0xBC91_4434_A6A7_5D3E)),
        (number(0x3FF2_4898_5D53_178C), number(0x3C81_8782_747B_5C5C)),
        (number(0x3FF2_58E0_29B0_B840), number(0x3C90_63CD_6B2A_D386)),
        (number(0x3FF2_690B_4441_706E), number(0xBC9B_94A2_E5A2_F6FB)),
        (number(0x3FF2_791A_2A2A_733B), number(0xBC91_142F_9D6A_FEC0)),
        (number(0x3FF2_890D_5530_8176), number(0xBC8B_DAA8_9837_4CE0)),
        (number(0x3FF2_98E5_3BD7_A9D4), number(0x3C7B_6DD3_EA77_9B27)),
        (number(0x3FF2_A8A2_5181_90FD), number(0x3C96_FB95_7D37_9F18)),
        (number(0x3FF2_B845_068A_5651), number(0xBC70_2E11_3123_EC93)),
        (number(0x3FF2_C7CD_C864_28FA), number(0x3C8B_2726_10CA_B7F6)),
        (number(0x3FF2_D73D_01B1_9FA6), number(0xBC86_7CA2_C51D_9C92)),
        (number(0x3FF2_E693_1A5E_E400), number(0x3C72_5270_D2C1_484C)),
        (number(0x3FF2_F5D0_77B9_C210), number(0xBC90_429F_9649_71BE)),
        (number(0x3FF3_04F5_7C88_AA80), number(0xBC72_2845_F451_2731)),
        (number(0x3FF3_1402_8920_B5FD), number(0xBC93_2CBF_6415_910F)),
        (number(0x3FF3_22F7_FB7A_B6E9), number(0xBC69_BA07_84D2_68C1)),
        (number(0x3FF3_31D6_2F47_65E5), number(0x3C8A_AAEF_799E_791D)),
        (number(0x3FF3_409D_7E02_B4DF), number(0x3C99_C7C9_41D7_EFE4)),
        (number(0x3FF3_4F4E_3F06_53B1), number(0xBC9A_076F_7987_6E4B)),
        (number(0x3FF3_5DE8_C79B_70A7), number(0x3C70_6F6B_E54E_5A4B)),
        (number(0x3FF3_6C6D_6B0B_BEC0), number(0xBC94_EE10_9F45_FB23)),
        (number(0x3FF3_7ADC_7AB1_CAC0), number(0x3C91_C3D4_7251_A8BB)),
        (number(0x3FF3_8936_4608_A7DE), number(0xBC9A_AB31_95E6_D924)),
        (number(0x3FF3_977B_1ABA_FC18), number(0x3C84_6C21_6668_B2FE)),
        (number(0x3FF3_A5AB_44B1_7406), number(0x3C59_8353_8DD9_FA78)),
        (number(0x3FF3_B3C7_0E20_A54F), number(0x3C9E_DBC0_8094_4CFE)),
        (number(0x3FF3_C1CE_BF96_66BE), number(0x3C90_25F8_CC24_CE2A)),
        (number(0x3FF3_CFC2_A006_A45D), number(0xBC79_8DEC_B6E3_4CA1)),
        (number(0x3FF3_DDA2_F4D7_B5CA), number(0xBC99_EFDD_82EA_1242)),
        (number(0x3FF3_EB70_01EE_3C8A), number(0xBC58_7F82_854F_8185)),
        (number(0x3FF3_F92A_09B8_8FDE), number(0xBC77_8773_9403_5479)),
        (number(0x3FF4_06D1_4D39_BB44), number(0xBC87_6AD5_C4FD_4571)),
        (number(0x3FF4_1466_0C14_149B), number(0xBC88_1C10_A32F_5411)),
        (number(0x3FF4_21E8_8493_6E8D), number(0xBC9D_9B90_F653_7DD2)),
    ],
    [
        (number(0x3FF4_360A_7A7D_5067), number(0x3C45_12D5_1A04_C555)),
        (number(0x3FF4_50A4_A59C_283A), number(0xBC91_8F5B_DFDD_926A)),
        (number(0x3FF4_6AF9_D941_CE07), number(0x3C95_06E0_AAB2_2742)),
        (number(0x3FF4_850B_CDBF_139F), number(0xBC8C_E0E3_59B7_CD24)),
        (number(0x3FF4_9EDC_2A15_1B49), number(0xBC90_03F5_ED6C_4D1E)),
        (number(0x3FF4_B86C_84E1_709B), number(0x3C82_4C19_042B_1142)),
        (number(0x3FF4_D1BE_653A_59C1), number(0x3C3C_7140_C88C_BD5C)),
        (number(0x3FF4_EAD3_437C_A46E), number(0xBC97_B387_8202_559D)),
        (number(0x3FF5_03AC_8A0C_13B1), number(0xBC81_21CE_B4DA_F1D5)),
        (number(0x3FF5_1C4B_9607_790B), number(0x3C6A_BA07_A21E_98B1)),
        (number(0x3FF5_34B1_B7F1_6B11), number(0xBC95_1224_FFBC_9C2B)),
        (number(0x3FF5_4CE0_344E_7657), number(0xBC88_41FC_8B99_9648)),
        (number(0x3FF5_64D8_4439_91F9), number(0x3C8A_C32B_918C_A61C)),
        (number(0x3FF5_7C9B_15EF_8F92), number(0x3C90_A9B3_1B13_21CE)),
        (number(0x3FF5_9429_CD52_2EBE), number(0xBC9C_21F2_1A5A_FF39)),
        (number(0x3FF5_AB85_8463_6E06), number(0xBC72_26BA_5251_DD78)),
        (number(0x3FF5_C2AF_4BB9_A646), number(0xBC8B_8256_2A2A_EA89)),
        (number(0x3FF5_D9A8_2AEC_F1DF), number(0xBC8A_AEBF_B3A6_175C)),
        (number(0x3FF5_F071_20FE_56A3), number(0xBC8E_633E_C6A6_EE24)),
        (number(0x3FF6_070B_24B9_1FB7), number(0xBC91_19EE_50AC_7AC5)),
        (number(0x3FF6_1D77_250E_CC08), number(0x3C3C_24D8_DC19_42BE)),
        (number(0x3FF6_33B6_096D_EE03), number(0x3C64_25D7_73EA_09EC)),
        (number(0x3FF6_49C8_B214_5209), number(0xBC85_8995_78A6_26E3)),
        (number(0x3FF6_5FAF_F85C_BA8F), number(0x3C80_CDD9_B367_F67A)),
        (number(0x3FF6_756C_AF08_7ADA), number(0x3C3C_ED2B_F3AC_FA03)),
        (number(0x3FF6_8AFF_A285_33C4), number(0x3C6B_2745_40FA_9CC5)),
        (number(0x3FF6_A069_992E_F109), number(0xBC8F_FD7F_EB8A_86F9)),
        (number(0x3FF6_B5AB_538E_E0EF), number(0xBC2D_68EB_2F47_EB3B)),
        (number(0x3FF6_CAC5_8C96_DBFE), number(0x3C91_A646_FC71_816B)),
        (number(0x3FF6_DFB8_F9D9_EE8E), number(0x3C8D_0B2A_1FA0_34AD)),
        (number(0x3FF6_F486_4BC2_1276), number(0x3C93_35E1_F486_4B96)),
        (number(0x3FF7_092E_2DC3_43E2), number(0x3C97_915F_10AC_22CC)),
        (number(0x3FF7_1DB1_468C_1953), number(0xBC5C_FB37_2427_65BC)),
        (number(0x3FF7_3210_3834_040E), number(0x3C97_2F50_418A_D819)),
        (number(0x3FF7_464B_A067_5BBD), number(0x3C92_1818_9B12_A441)),
        (number(0x3FF7_5A64_1891_5597), number(0xBC96_EFF3_EBDE_A24D)),
        (number(0x3FF7_6E5A_3604_0554), number(0xBC9E_5C8D_A044_9D2B)),
        (number(0x3FF7_822E_8A1E_8425), number(0x3C98_6BEE_3FE8_1DDA)),
        (number(0x3FF7_95E1_A271_580F), number(0x3C7C_4A8F_3FF7_90FE)),
        (number(0x3FF7_A974_08E1_344C), number(0xBBEB_347E_8265_2BC1)),
        (number(0x3FF7_BCE6_43C8_29DA), number(0xBC70_A280_2B5B_B8E7)),
        (number(0x3FF7_D038_D615_5DC5), number(0xBC9F_D583_585E_6A64)),
        (number(0x3FF7_E36C_3F6B_5972), number(0xBC3A_9825_4853_6075)),
        (number(0x3FF7_F680_FC3D_07F0), number(0xBC90_E458_3656_F7F8)),
        (number(0x3FF8_0977_85E9_720F), number(0xBC98_ED09_39CF_51A5)),
        (number(0x3FF8_1C50_52D6_4A09), number(0x3C89_8ECE_B567_719C)),
        (number(0x3FF8_2F0B_D689_5669), number(0x3C81_2DC3_987F_7A88)),
        (number(0x3FF8_41AA_81C0_CAEF), number(0x3C91_B85A_6B7D_9E4A)),
        (number(0x3FF8_542C_C28A_9D61), number(0x3C6E_003D_7DE9_CBCB)),
        (number(0x3FF8_6693_045A_E34B), number(0x3C90_C8AA_D94A_3409)),
        (number(0x3FF8_78DD_B021_4507), number(0xBC94_AC59_311C_9CA7)),
        (number(0x3FF8_8B0D_2C5D_9194), number(0x3C90_1B28_3FA9_C487)),
        (number(0x3FF8_9D21_DD33_7E3C), number(0xBC94_665B_46BA_702E)),
        (number(0x3FF8_AF1C_247D_9C38), number(0xBC81_040E_2260_10B0)),
        (number(0x3FF8_C0FC_61DF_8E28), number(0xBC9B_1876_1A6D_2E5F)),
        (number(0x3FF8_D2C2_F2D7_866D), number(0x3C81_50BB_EEF6_C0DD)),
        (number(0x3FF8_E470_32CF_1725), number(0x3C9A_6305_7F2F_BE1A)),
        (number(0x3FF8_F604_7B2B_5BE4), number(0x3C74_B99A_5810_807B)),
        (number(0x3FF9_0780_235C_84F1), number(0xBC9D_3E98_B45B_6015)),
        (number(0x3FF9_18E3_80EC_CB53), number(0x3C9E_435E_5C9C_99D0)),
        (number(0x3FF9_2A2E_E78E_D4A0), number(0x3C83_640F_2ADF_C19F)),
        (number(0x3FF9_3B62_A92B_8D06), number(0x3C85_9718_84D3_C5EB)),
        (number(0x3FF9_4C7F_15EF_7DDF), number(0x3C8E_92DE_1693_7FDB)),
        (number(0x3FF9_5D84_7C57_A699), number(0x3C9A_C2B6_4495_27F4)),
    ],
    [
        (number(0x3FF9_76E2_11B4_A5FE), number(0xBC97_4309_BBBC_29B4)),
        (number(0x3FF9_9866_57FE_DFE5), number(0xBC46_48D6_60A2_5307)),
        (number(0x3FF9_B993_B9C8_6EF1), number(0xBC8A_359A_F64C_7E4A)),
        (number(0x3FF9_DA6C_61D4_A876), number(0x3C87_E79A_215B_A6FA)),
        (number(0x3FF9_FAF2_6517_4ED7), number(0xBC86_2BF0_737D_0DCF)),
        (number(0x3FFA_1B27_C3DE_082C), number(0x3C86_EEED_FDCF_40FE)),
        (number(0x3FFA_3B0E_6AE5_F371), number(0xBC89_3E65_985D_779B)),
        (number(0x3FFA_5AA8_345E_F361), number(0xBC85_6E45_EFDB_C354)),
        (number(0x3FFA_79F6_E8DE_207E), number(0x3C62_7864_8DB4_8834)),
        (number(0x3FFA_98FC_4040_B1D2), number(0xBC81_5A79_B6C8_E45B)),
        (number(0x3FFA_B7B9_E280_8DB9), number(0x3C81_7028_8B67_D34A)),
        (number(0x3FFA_D631_687B_98D1), number(0x3C8F_12EE_D6A6_EE13)),
        (number(0x3FFA_F464_5CAE_C0AB), number(0x3C85_11E8_E748_CA9D)),
        (number(0x3FFB_1254_3BE5_A9E6), number(0xBC93_2019_943C_97E8)),
        (number(0x3FFB_3002_75DF_D579), number(0xBC9C_1ADF_5C4B_C0AE)),
        (number(0x3FFB_4D70_6DEB_FF10), number(0x3C93_4837_FF75_B439)),
        (number(0x3FFB_6A9F_7B7A_662A), number(0xBC7A_9AFD_8F8D_21E6)),
        (number(0x3FFB_8790_EAA6_A4F5), number(0xBC92_AFAA_7DF0_AB1C)),
        (number(0x3FFB_A445_FCB9_AAB9), number(0x3C8B_7AE4_4678_7E04)),
        (number(0x3FFB_C0BF_E8A4_6375), number(0x3C86_428A_C00F_0689)),
        (number(0x3FFB_DCFF_DB73_8B6A), number(0x3C9F_1FDA_7D6D_46FA)),
        (number(0x3FFB_F906_F8BD_2368), number(0xBC5C_F88A_CE4A_8968)),
        (number(0x3FFC_14D6_5B07_F181), number(0x3C63_82F8_C114_A3BA)),
        (number(0x3FFC_306F_142D_71A4), number(0x3C67_B2D2_02B4_C0E8)),
        (number(0x3FFC_4BD2_2DB6_91F3), number(0xBC86_E8C6_4AC8_912D)),
        (number(0x3FFC_6700_A933_8FDB), number(0x3C89_A3D5_8F7B_1F37)),
        (number(0x3FFC_81FB_808F_449F), number(0xBC96_5B64_CC53_EDC3)),
        (number(0x3FFC_9CC3_A65E_2A31), number(0x3C9B_9147_6886_0F29)),
        (number(0x3FFC_B75A_0629_5C0F), number(0xBC93_D6EB_9DA7_D703)),
        (number(0x3FFC_D1BF_84B5_D2C4), number(0xBC92_0DB4_0F9D_492D)),
        (number(0x3FFC_EBF5_0048_147F), number(0xBC5C_4EAE_61E2_A4C4)),
        (number(0x3FFD_05FB_50E4_90D6), number(0x3C8D_7CB3_0C34_B8D2)),
        (number(0x3FFD_1FD3_488C_DA32), number(0xBC80_AA76_A42B_961D)),
        (number(0x3FFD_397D_B379_EBD2), number(0x3C99_38B4_FFCE_3CD1)),
        (number(0x3FFD_52FB_5853_A832), number(0x3C74_B4B3_5451_C15D)),
        (number(0x3FFD_6C4C_F865_B891), number(0xBC64_B755_E9D0_2DEA)),
        (number(0x3FFD_8573_4FD1_F3C0), number(0xBC94_310B_6DEC_7592)),
        (number(0x3FFD_9E6F_15C0_6FB9), number(0x3C92_1334_9D9A_1262)),
        (number(0x3FFD_B740_FC8D_5F48), number(0xBC93_8617_A360_623C)),
        (number(0x3FFD_CFE9_B1F4_DAC7), number(0x3C9B_495E_BAB8_36B6)),
        (number(0x3FFD_E869_DF3C_B120), number(0xBC91_9C1E_4640_D715)),
        (number(0x3FFE_00C2_295C_5C2B), number(0x3C8B_06A7_17A6_BE76)),
        (number(0x3FFE_18F3_3123_3216), number(0xBC95_E21C_FD02_1525)),
        (number(0x3FFE_30FD_935C_EB9C), number(0xBC70_50B0_4310_6D9B)),
        (number(0x3FFE_48E1_E8F4_95A0), number(0x3C9C_3396_B2D0_8731)),
        (number(0x3FFE_60A0_C716_0326), number(0x3C92_AAE2_F29B_7727)),
        (number(0x3FFE_783A_BF4D_D37E), number(0x3C84_44A0_B443_33E8)),
        (number(0x3FFE_8FB0_5FA8_1F3F), number(0xBC8F_5216_DB75_B2AF)),
        (number(0x3FFE_A702_32CD_DD87), number(0x3C85_9D65_7BCB_C53D)),
        (number(0x3FFE_BE30_C021_1201), number(0xBC9C_2B7E_364E_EFFA)),
        (number(0x3FFE_D53C_8BD7_D31E), number(0x3C3F_F9C7_1917_A8B3)),
        (number(0x3FFE_EC26_1716_3733), number(0xBC67_4E3A_65BB_3699)),
        (number(0x3FFF_02ED_E007_3622), number(0xBC96_E39A_C6E5_109A)),
        (number(0x3FFF_1994_61F4_8C9A), number(0xBC30_FFDD_361C_98B6)),
        (number(0x3FFF_301A_155D_AD26), number(0xBC9E_C2A8_36D6_D6EC)),
        (number(0x3FFF_467F_700D_CA8D), number(0x3C62_0A1F_D61A_0CCF)),
        (number(0x3FFF_5CC4_E531_0681), number(0xBC9B_0434_138F_A31D)),
        (number(0x3FFF_72EA_E568_CED0), number(0xBC93_AAE1_D81F_74CC)),
        (number(0x3FFF_88F1_DEDF_72F0), number(0x3C50_25D9_A04E_53DD)),
        (number(0x3FFF_9EDA_3D5A_FB09), number(0xBC96_6DEE_CDBB_D836)),
        (number(0x3FFF_B4A4_6A4F_493A), number(0xBC80_9A84_59AF_80E8)),
        (number(0x3FFF_CA50_CCEF_8D62), number(0xBC9E_986D_32B9_35B7)),
        (number(0x3FFF_DFDF_CA3F_132D), number(0xBC9D_F228_DB8A_F1BC)),
        (number(0x3FFF_F551_C521_71DD), number(0xBC85_78F6_D908_9771)),
    ],
];

/// The polynomial of the cube root after the reduction by the table: computed by [`CUBE_ROOT_DERIVED`], the binomial
/// series economized over the interval of the remainder. Equal to it in every bit, by the check of this module.
pub(super) const CUBE_ROOT: [f64; 6] = [
    number(0x3FD5_5555_5555_5558),
    number(0xBFBC_71C7_1C71_C73B),
    number(0x3FAF_9ADD_3BB1_85ED),
    number(0xBFA5_11E8_D23C_F9F9),
    number(0x3F9E_E788_4D90_D484),
    number(0xBF98_0981_2BFD_9245),
];

/// The `f64` with the bits `bits`: the form of every number of the tables, exact by construction.
const fn number(bits: u64) -> f64 {
    f64::from_bits(bits)
}

/// Whether two numbers have the same bits: the comparison of a literal with its derivation, so that a sign of zero or
/// a last bit counts too.
const fn same_value(a: &f64, b: &f64) -> bool {
    a.to_bits() == b.to_bits()
}

/// Whether two double-doubles have the same bits ([`same_value`]).
const fn same_pair(a: &(f64, f64), b: &(f64, f64)) -> bool {
    same_value(&a.0, &b.0) && same_value(&a.1, &b.1)
}

/// Whether two lists of numbers have the same length and bits ([`same_value`]).
const fn same_values(a: &[f64], b: &[f64]) -> bool {
    if a.len() != b.len() {
        return false;
    }
    let mut i = 0;
    while i < a.len() {
        if !same_value(&a[i], &b[i]) {
            return false;
        }
        i += 1;
    }
    true
}

/// Whether two lists of double-doubles have the same length and bits ([`same_pair`]).
const fn same_pairs(a: &[(f64, f64)], b: &[(f64, f64)]) -> bool {
    if a.len() != b.len() {
        return false;
    }
    let mut i = 0;
    while i < a.len() {
        if !same_pair(&a[i], &b[i]) {
            return false;
        }
        i += 1;
    }
    true
}

/// Whether two lists of words are equal.
const fn same_words(a: &[u64], b: &[u64]) -> bool {
    if a.len() != b.len() {
        return false;
    }
    let mut i = 0;
    while i < a.len() {
        if a[i] != b[i] {
            return false;
        }
        i += 1;
    }
    true
}

/// Whether the rows of two tables of the cube root have the same bits ([`same_pairs`]).
const fn same_rows(a: &[[(f64, f64); CBRT_TABLE_SIZE]; 3], b: &[[(f64, f64); CBRT_TABLE_SIZE]; 3]) -> bool {
    same_pairs(&a[0], &b[0]) && same_pairs(&a[1], &b[1]) && same_pairs(&a[2], &b[2])
}

/// Whether two bases of the logarithm are the same, every number in its bits ([`same_value`]).
const fn same_base(a: &LogBase, b: &LogBase) -> bool {
    same_pairs(&a.table, &b.table)
        && same_values(&a.two, &b.two)
        && same_pair(&a.factor, &b.factor)
        && a.natural == b.natural
}

/// Whether two lists of Taylor expansions have the same length and bits ([`same_value`]).
const fn same_expansions(a: &[Taylor], b: &[Taylor]) -> bool {
    if a.len() != b.len() {
        return false;
    }
    let mut i = 0;
    while i < a.len() {
        let (x, y) = (&a[i], &b[i]);
        if !(same_pair(&x.value, &y.value) && same_pair(&x.slope, &y.slope) && same_values(&x.higher, &y.higher)) {
            return false;
        }
        i += 1;
    }
    true
}

/// Whether two rational functions have the same coefficients, in their bits ([`same_values`]).
const fn same_rational(a: &([f64; 6], [f64; 5]), b: &([f64; 6], [f64; 5])) -> bool {
    same_values(&a.0, &b.0) && same_values(&a.1, &b.1)
}

/// The comparison of every literal with its derivation, each by the function of its shape: the check when this crate
/// compiles, and the test that prints the literals of the derivations.
macro_rules! checked {
    ($($literal:ident is $derived:ident by $same:ident;)*) => {
        /// Fails the compilation of this crate if a literal differs from its derivation in a bit. Evaluated once, here;
        /// the crates that call the functions see the literals only. Not in the build of this crate's own tests, where
        /// the test `every_literal_is_its_derivation` makes the same comparisons and prints the literal of every
        /// derivation that differs, which a failed compilation could not.
        #[cfg(not(test))]
        const _: () = {
            $(assert!($same(&$literal, &$derived), concat!(stringify!($literal), " differs from its derivation"));)*
        };

        /// The name and the literal of every derivation that differs from its literal ([`tests::Literal`]).
        #[cfg(test)]
        fn differing() -> Vec<(&'static str, String)> {
            use tests::Literal;
            let mut out = Vec::new();
            $(if !$same(&$literal, &$derived) {
                out.push((stringify!($literal), $derived.literal()));
            })*
            out
        }
    };
}

checked! {
    TWO_OVER_PI is TWO_OVER_PI_DERIVED by same_words;
    HALF_PI is HALF_PI_DERIVED by same_pair;
    HALF_PI_PIECES is HALF_PI_PIECES_DERIVED by same_values;
    HALF_PI_TAIL is HALF_PI_TAIL_DERIVED by same_value;
    SINE is SINE_DERIVED by same_values;
    COSINE is COSINE_DERIVED by same_values;
    LN_2_DOUBLE is LN_2_DOUBLE_DERIVED by same_pair;
    LN_2_PIECES is LN_2_PIECES_DERIVED by same_values;
    INVERSE_LN_2 is INVERSE_LN_2_DERIVED by same_pair;
    TWO_TO_FRACTIONS is TWO_TO_FRACTIONS_DERIVED by same_pairs;
    EXPONENTIAL is EXPONENTIAL_DERIVED by same_values;
    LOG_MIDDLES is LOG_MIDDLES_DERIVED by same_pairs;
    NATURAL is NATURAL_DERIVED by same_base;
    BINARY is BINARY_DERIVED by same_base;
    DECIMAL is DECIMAL_DERIVED by same_base;
    LOGARITHM is LOGARITHM_DERIVED by same_values;
    LOGARITHM_NEAR_ONE is LOGARITHM_NEAR_ONE_DERIVED by same_values;
    ATAN_TAYLOR is ATAN_TAYLOR_DERIVED by same_expansions;
    ASIN_RATIONAL is ASIN_RATIONAL_DERIVED by same_rational;
    CBRT_MIDDLES is CBRT_MIDDLES_DERIVED by same_pairs;
    CBRT_TABLE is CBRT_TABLE_DERIVED by same_rows;
    CUBE_ROOT is CUBE_ROOT_DERIVED by same_values;
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A value written as the Rust expression of its literal, in the form of the tables: numbers as [`number`] of
    /// their bits and words in hexadecimal, both in groups of four digits, so that the literal has exactly the value.
    pub(super) trait Literal {
        /// The expression.
        fn literal(&self) -> String;
    }

    /// The hexadecimal digits of `bits`, in groups of four.
    fn grouped_hex(bits: u64) -> String {
        let digits = format!("{bits:016X}");
        let groups: Vec<&str> = (0..4).map(|k| &digits[4 * k..4 * k + 4]).collect();
        format!("0x{}", groups.join("_"))
    }

    impl Literal for f64 {
        fn literal(&self) -> String {
            format!("number({})", grouped_hex(self.to_bits()))
        }
    }

    impl Literal for u64 {
        fn literal(&self) -> String {
            grouped_hex(*self)
        }
    }

    impl Literal for bool {
        fn literal(&self) -> String {
            self.to_string()
        }
    }

    impl<A: Literal, B: Literal> Literal for (A, B) {
        fn literal(&self) -> String {
            format!("({}, {})", self.0.literal(), self.1.literal())
        }
    }

    impl<T: Literal, const N: usize> Literal for [T; N] {
        fn literal(&self) -> String {
            let items: Vec<String> = self.iter().map(Literal::literal).collect();
            format!("[{}]", items.join(", "))
        }
    }

    impl Literal for LogBase {
        fn literal(&self) -> String {
            format!(
                "LogBase {{ table: {}, two: {}, factor: {}, natural: {} }}",
                self.table.literal(),
                self.two.literal(),
                self.factor.literal(),
                self.natural.literal()
            )
        }
    }

    impl Literal for Taylor {
        fn literal(&self) -> String {
            format!(
                "Taylor {{ value: {}, slope: {}, higher: {} }}",
                self.value.literal(),
                self.slope.literal(),
                self.higher.literal()
            )
        }
    }

    #[test]
    fn every_literal_is_its_derivation() {
        let differing = differing();
        let printed: Vec<String> = differing
            .iter()
            .map(|(name, literal)| format!("{name} = {literal};"))
            .collect();
        assert!(
            differing.is_empty(),
            "literals that differ from their derivations; their derivations as literals:\n{}",
            printed.join("\n")
        );
    }

    #[test]
    fn a_literal_has_the_bits_of_its_value() {
        assert_eq!(1.0f64.literal(), "number(0x3FF0_0000_0000_0000)");
        assert_eq!((-0.0f64).literal(), "number(0x8000_0000_0000_0000)");
        assert_eq!(0xA2F9_836E_4E44_1529u64.literal(), "0xA2F9_836E_4E44_1529");
        assert_eq!(
            [(0.5, 0.0)].literal(),
            "[(number(0x3FE0_0000_0000_0000), number(0x0000_0000_0000_0000))]"
        );
    }

    #[test]
    fn a_number_differs_from_another_in_its_bits_alone() {
        assert!(same_value(&1.0, &1.0));
        assert!(!same_value(&0.0, &-0.0), "the sign of zero counts");
        assert!(
            !same_value(&1.0, &f64::from_bits(1.0f64.to_bits() + 1)),
            "the last bit counts"
        );
        assert!(!same_values(&[1.0], &[1.0, 2.0]), "the length counts");
        assert!(!same_words(&[1, 2], &[1, 3]));
        assert!(same_pairs(&[(1.0, 2.0)], &[(1.0, 2.0)]));
    }
}

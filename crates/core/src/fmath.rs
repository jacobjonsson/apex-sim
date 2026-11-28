pub trait PortableMath: Copy {
    fn psin(self) -> Self;
    fn pcos(self) -> Self;
    fn ptan(self) -> Self;
    fn pasin(self) -> Self;
    fn pacos(self) -> Self;
    fn patan(self) -> Self;
    fn patan2(self, x: Self) -> Self;
    fn psin_cos(self) -> (Self, Self);
    fn psinh(self) -> Self;
    fn pcosh(self) -> Self;
    fn ptanh(self) -> Self;
    fn pexp(self) -> Self;
    fn pexp2(self) -> Self;
    fn pexp_m1(self) -> Self;
    fn pln(self) -> Self;
    fn pln_1p(self) -> Self;
    fn plog2(self) -> Self;
    fn plog10(self) -> Self;
    fn ppowf(self, n: Self) -> Self;
    fn phypot(self, other: Self) -> Self;
    fn pcbrt(self) -> Self;
}

macro_rules! portable_math {
    ($t:ty, $sin:ident, $cos:ident, $tan:ident, $asin:ident, $acos:ident, $atan:ident,
     $atan2:ident, $sincos:ident, $sinh:ident, $cosh:ident, $tanh:ident, $exp:ident,
     $exp2:ident, $expm1:ident, $log:ident, $log1p:ident, $log2:ident, $log10:ident,
     $pow:ident, $hypot:ident, $cbrt:ident) => {
        impl PortableMath for $t {
            fn psin(self) -> Self {
                libm::$sin(self)
            }
            fn pcos(self) -> Self {
                libm::$cos(self)
            }
            fn ptan(self) -> Self {
                libm::$tan(self)
            }
            fn pasin(self) -> Self {
                libm::$asin(self)
            }
            fn pacos(self) -> Self {
                libm::$acos(self)
            }
            fn patan(self) -> Self {
                libm::$atan(self)
            }
            fn patan2(self, x: Self) -> Self {
                libm::$atan2(self, x)
            }
            fn psin_cos(self) -> (Self, Self) {
                libm::$sincos(self)
            }
            fn psinh(self) -> Self {
                libm::$sinh(self)
            }
            fn pcosh(self) -> Self {
                libm::$cosh(self)
            }
            fn ptanh(self) -> Self {
                libm::$tanh(self)
            }
            fn pexp(self) -> Self {
                libm::$exp(self)
            }
            fn pexp2(self) -> Self {
                libm::$exp2(self)
            }
            fn pexp_m1(self) -> Self {
                libm::$expm1(self)
            }
            fn pln(self) -> Self {
                libm::$log(self)
            }
            fn pln_1p(self) -> Self {
                libm::$log1p(self)
            }
            fn plog2(self) -> Self {
                libm::$log2(self)
            }
            fn plog10(self) -> Self {
                libm::$log10(self)
            }
            fn ppowf(self, n: Self) -> Self {
                libm::$pow(self, n)
            }
            fn phypot(self, other: Self) -> Self {
                libm::$hypot(self, other)
            }
            fn pcbrt(self) -> Self {
                libm::$cbrt(self)
            }
        }
    };
}

portable_math!(
    f64, sin, cos, tan, asin, acos, atan, atan2, sincos, sinh, cosh, tanh, exp, exp2, expm1, log,
    log1p, log2, log10, pow, hypot, cbrt
);
portable_math!(
    f32, sinf, cosf, tanf, asinf, acosf, atanf, atan2f, sincosf, sinhf, coshf, tanhf, expf, exp2f,
    expm1f, logf, log1pf, log2f, log10f, powf, hypotf, cbrtf
);

#[cfg(test)]
mod tests {
    use super::PortableMath;

    fn bits(values: &[f64]) -> Vec<u64> {
        values.iter().map(|v| v.to_bits()).collect()
    }

    #[test]
    #[allow(clippy::disallowed_methods)]
    fn agrees_with_the_platform_library_to_a_few_ulps() {
        for i in -2000..2000 {
            let x = f64::from(i) * 0.00731;
            let pairs = [
                (x.psin(), x.sin()),
                (x.pcos(), x.cos()),
                (x.patan(), x.atan()),
                (x.ptanh(), x.tanh()),
                ((x * 0.1).pexp(), (x * 0.1).exp()),
                (x.abs().pln(), x.abs().ln()),
                (x.abs().ppowf(1.37), x.abs().powf(1.37)),
                (x.phypot(0.4), x.hypot(0.4)),
                (x.patan2(-0.3), x.atan2(-0.3)),
            ];
            for (portable, platform) in pairs {
                let ulp = (portable.to_bits() as i64 - platform.to_bits() as i64).abs();
                assert!(
                    ulp <= 4 || (portable.is_nan() && platform.is_nan()),
                    "x = {x}: {portable} against {platform}"
                );
            }
        }
    }

    #[test]
    fn results_are_the_same_bits_on_every_system() {
        let x = [0.3_f64, 1.7, -2.9, 12.5];
        let computed: Vec<f64> = x
            .iter()
            .flat_map(|&v| [v.psin(), v.pcos(), v.patan(), v.pexp(), v.abs().ppowf(0.6)])
            .collect();
        assert_eq!(
            bits(&computed),
            [
                4598995238688307763_u64,
                4606780125658155450,
                4598922038761926406,
                4608758042795448982,
                4602419292485661470,
                4607107342086936758,
                13817182169277295750,
                4607358384613504671,
                4617849135285794982,
                4608870793219282204,
                13821159922664485091,
                13830292870061572297,
                13831629630885160176,
                4588090502742762766,
                4611209792287032660,
                13812815453873098683,
                4607162587461875572,
                4609393534630768728,
                4688353611944933990,
                4616810451093858103,
            ]
        );
    }
}

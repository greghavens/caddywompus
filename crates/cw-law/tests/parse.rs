//! Reading law expression text.

use cw_law::{Class, DataKind, LawData, LawError, Session, str_to_law};

fn stop(text: &str) -> Result<Option<cw_law::Law>, LawError> {
    str_to_law(text.as_bytes(), &[], &mut { Session::STOP })
}

fn law(text: &str) -> cw_law::Law {
    stop(text).expect("reads").expect("gives a law")
}

fn dims(text: &str) -> (i32, i32) {
    let l = law(text);
    (l.take_dim().unwrap(), l.return_dim().unwrap())
}

#[test]
fn numbers_inputs_and_operators() {
    assert_eq!(law("2.5").class(), None);
    assert!(law("2.5").is_constant().unwrap());
    assert_eq!(dims("X"), (1, 1));
    assert_eq!(dims("Y"), (2, 1));
    assert_eq!(dims("z"), (3, 1));
    assert_eq!(dims("A4"), (4, 1));
    assert_eq!(law("X+1").class(), Some(Class::Plus));
    assert_eq!(law("X*Y").class(), Some(Class::Times));
    assert_eq!(dims("X*Y"), (2, 1));
}

#[test]
fn loosest_operator_is_split_first() {
    assert_eq!(law("X+Y*Z").class(), Some(Class::Plus));
    assert_eq!(law("X*Y+Z").class(), Some(Class::Plus));
    assert_eq!(law("(X+Y)*Z").class(), Some(Class::Times));
    assert_eq!(law("X^2-1").class(), Some(Class::Minus));
    assert_eq!(law("X<1 OR X>2").class(), Some(Class::Or));
}

#[test]
fn spaces_and_case_are_ignored_and_digit_letter_multiplies() {
    assert_eq!(law(" sin ( x ) ").class(), Some(Class::Sin));
    assert_eq!(law("2X").class(), Some(Class::Times));
    assert_eq!(law("2E+3").class(), None);
}

#[test]
fn classes_with_arguments() {
    assert_eq!(dims("VEC(X,Y,Z)"), (3, 3));
    assert_eq!(dims("MAX(X,1)"), (1, 1));
    assert_eq!(law("PI").class(), Some(Class::Pi));
}

#[test]
fn empty_text_is_zero_and_null_is_no_law() {
    assert!(law("").is_constant().unwrap());
    assert!(stop("NULL").unwrap().is_none());
    assert!(stop("null").unwrap().is_none());
}

#[test]
fn wrong_argument_sizes_are_problems() {
    // SIN takes one value; a vector is a problem.
    assert_eq!(stop("SIN(VEC(X,Y))").unwrap_err(), LawError::Problem);
    // Carrying on, the law is built anyway.
    let mut s = Session::CARRY_ON;
    let l = str_to_law(b"SIN(VEC(X,Y))", &[], &mut s).unwrap().unwrap();
    assert_eq!(l.class(), Some(Class::Sin));
    assert!(s.problem_found());
}

#[test]
fn dividing_by_a_vector_is_a_hard_error_when_carrying_on() {
    assert_eq!(stop("X/VEC(X,Y)").unwrap_err(), LawError::Problem);
    let mut s = Session::CARRY_ON;
    assert_eq!(
        str_to_law(b"X/VEC(X,Y)", &[], &mut s).unwrap_err(),
        LawError::Hard(0x1771b)
    );
}

#[test]
fn step_needs_rising_constant_breakpoints() {
    assert_eq!(law("STEP(X,1,Y)").class(), Some(Class::Step));
    assert!(stop("STEP(X,1,Y,0,Z)").is_err());
    let mut s = Session::CARRY_ON;
    assert_eq!(
        str_to_law(b"STEP(X,1,Y,0,Z)", &[], &mut s).unwrap_err(),
        LawError::Hard(0x17715)
    );
    let mut s = Session::CARRY_ON;
    assert_eq!(
        str_to_law(b"STEP(X,1)", &[], &mut s).unwrap_err(),
        LawError::Hard(0x17713)
    );
}

#[test]
fn term_takes_a_whole_number_within_the_outputs() {
    assert_eq!(law("TERM(VEC(X,Y),2)").class(), Some(Class::Term));
    assert_eq!(stop("TERM(VEC(X,Y),3)").unwrap_err(), LawError::Problem);
    let mut s = Session::CARRY_ON;
    assert_eq!(
        str_to_law(b"TERM(VEC(X,Y),1.5)", &[], &mut s).unwrap_err(),
        LawError::Hard(0x1770d)
    );
}

#[test]
fn law_data_by_position() {
    let data = [Some(LawData::new(DataKind::Curve))];
    let mut s = Session::STOP;
    let l = str_to_law(b"CUR(EDGE1)", &data, &mut s).unwrap().unwrap();
    assert_eq!((l.take_dim().unwrap(), l.return_dim().unwrap()), (1, 3));
    // A surface where a curve is wanted is a problem.
    let data = [Some(LawData::new(DataKind::Surface))];
    assert_eq!(
        str_to_law(b"CUR(EDGE1)", &data, &mut { Session::STOP }).unwrap_err(),
        LawError::Problem
    );
    // LAW1 is the law a law item holds.
    let data = [Some(LawData::law(Some(law("X^2"))))];
    let l = str_to_law(b"LAW1+1", &data, &mut { Session::STOP })
        .unwrap()
        .unwrap();
    assert_eq!(l.class(), Some(Class::Plus));
}

#[test]
fn class_numbers() {
    assert_eq!(law("2").id().unwrap(), 0x17);
    assert_eq!(law("PI").id().unwrap(), 0x5a);
    assert_eq!(law("X").id().unwrap(), 0x3a);
    assert_eq!(law("X+1").id().unwrap(), 0x5c);
}

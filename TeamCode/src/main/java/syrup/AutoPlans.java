package syrup;
public final class AutoPlans {
  public static Plan auto1(){
    return new Plan(54, -41, 180, 24, 48, 48, "", 0).lateral(36)
      .curve(32.3, -49.9, 10, -49, 180, "", 0, true)
      .curve(-12.3, -48.1, -42, -37, 135, "", 0, false)
      .curve(-54, -21, -49, 4, 90, "", 0, false);
  }
}
